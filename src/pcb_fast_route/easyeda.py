"""EasyEDA Pro boards (.epcb2, or the .eprj3 folder project around one) for all tools of this package.

  python -m pcb_fast_route.easyeda info  board.epcb2                          layers, nets, rules, what is not understood
  python -m pcb_fast_route.easyeda kicad board.epcb2 -o board.kicad_pcb       the board as KiCad reads it
  python -m pcb_fast_route.easyeda back  board.epcb2 routed.kicad_pcb -o new.epcb2

The other tools take an .epcb2 or .eprj3 where they take a .kicad_pcb, and `-o new.epcb2` writes one: they see the board through
to_kicad(), and write_back() carries the tracks and vias that changed into a copy of the EasyEDA file.  Nothing else in the file is
touched.  Pours that lie near changed copper lose their old filling: rebuild them in EasyEDA (Shift+B), then run its DRC.

The format is EasyEDA's own, as of version 4.1: https://github.com/easyeda/easyeda-format-skill
Files hold mil with y upward, KiCad millimetres with y downward; no shift between them, so the KiCad board lies above its sheet.
"""
import argparse
import collections
import json
import math
import os
import pathlib
import secrets
import shutil
import sys

from shapely import STRtree, make_valid
from shapely.affinity import affine_transform
from shapely.geometry import LineString, Point, Polygon, box
from shapely.ops import polygonize, unary_union

MIL = 0.0254
TOP, BOTTOM, OUTLINE, MULTI = 1, 2, 11, 12
INNER = range(15, 47)
CLOSE = 0.003                       # mm: the same point, after two roundings
Record = collections.namedtuple('Record', 'type id body')


# ---- the file
def is_easyeda(path):
    path = str(path)
    return path.lower().endswith(('.epcb2', '.eprj3')) or (os.path.isdir(path) and any(pathlib.Path(path).glob('*.eprj3')))


def board_file(path):
    """the .epcb2 behind a path that may be a project"""
    p = pathlib.Path(path)
    if p.suffix.lower() == '.epcb2':
        return p
    if p.suffix.lower() == '.eprj3' and p.is_file():
        p = p.parent
    found = sorted((p / 'pcb').glob('*.epcb2'))
    if len(found) != 1:
        raise ValueError(f'{p}: {len(found)} boards in this project, name one: ' + ', '.join(map(str, found)))
    return found[0]


def split(line):
    """(head, body text) of a line of the file: {head}||{body}|"""
    head, end = json.JSONDecoder().raw_decode(line)
    rest = line[end:].rstrip('\r\n')
    if not rest.startswith('||'):
        raise ValueError(f'not an EasyEDA record: {line[:80]!r}')
    rest = rest[2:]
    return head, rest[:-1] if rest.endswith('|') else rest


class Document:
    def __init__(self, head):
        self.type, self.uuid = head['docType'], head.get('uuid', '')
        self.last, self.ticket = 0, 0               # line after its last one; highest ticket
        self.live = {}                              # id -> (ticket, Record); a record without a body is deleted

    def all(self, *types):
        return [r for _, r in self.live.values() if r.type in types and r.body is not None]


def documents(text):
    """[Document] of an .epcb2.  Lines are only ever added to such a file: for each id the one with the highest ticket counts."""
    docs, doc = [], None
    for n, line in enumerate(text.split('\n')):
        if not line.strip():
            continue
        head, body = split(line)
        if head['type'] == 'DOCHEAD':
            doc = Document(json.loads(body))
            docs.append(doc)
        elif doc is None:
            raise ValueError('no DOCHEAD at the start: not an .epcb2 file of EasyEDA Pro 3 or later')
        else:
            t, i = head.get('ticket', 0), head.get('id', head['type'])
            if i not in doc.live or t >= doc.live[i][0]:
                doc.live[i] = t, Record(head['type'], i, json.loads(body) if body.strip() else None)
            doc.ticket = max(doc.ticket, t)
        doc.last = n + 1
    return docs


# ---- shapes, still in mil and y upward
def _arc(p, q, angle, step=5.0):
    """points of an arc from p to q (both left out: p) that sweeps `angle` degrees, counter-clockwise positive"""
    a = math.radians(angle)
    d = math.dist(p, q)
    if d < 1e-9 or abs(math.sin(a / 2)) < 1e-9:
        return [q]
    k = 0.5 / math.tan(a / 2)
    cx, cy = (p[0] + q[0]) / 2 - (q[1] - p[1]) * k, (p[1] + q[1]) / 2 + (q[0] - p[0]) * k
    n = max(2, math.ceil(abs(angle) / step))
    out = []
    for i in range(1, n):
        c, s = math.cos(a * i / n), math.sin(a * i / n)
        out.append((cx + (p[0] - cx) * c - (p[1] - cy) * s, cy + (p[0] - cx) * s + (p[1] - cy) * c))
    return out + [q]


def _bezier(p, q, r, s, n=16):
    return [tuple((1 - t) ** 3 * a + 3 * (1 - t) ** 2 * t * b + 3 * (1 - t) * t * t * c + t ** 3 * d for a, b, c, d in zip(p, q, r, s))
            for t in (i / n for i in range(1, n + 1))]


def points(path):
    """points of one single polygon or line of the format"""
    if path[0] == 'R':
        x, y, w, h, rot, r = (list(path[1:]) + [0, 0, 0])[:6]
        g = box(x, y - h, x + w, y)
        r = min(r or 0, w / 2, h / 2)
        if r > 0:
            g = box(x + r, y - h + r, x + w - r, y - r) if w > 2 * r and h > 2 * r else LineString([(x + r, y - h + r), (x + w - r, y - r)])
            g = g.buffer(r, quad_segs=9) if g.length else Point(x + r, y - r).buffer(r, quad_segs=9)
        c, s = math.cos(math.radians(rot)), math.sin(math.radians(rot))
        return [(x + (u - x) * c - (v - y) * s, y + (u - x) * s + (v - y) * c) for u, v in g.exterior.coords]
    if path[0] == 'CIRCLE':
        return list(Point(path[1], path[2]).buffer(path[3], quad_segs=18).exterior.coords)
    out, how, i = [tuple(path[:2])], 'L', 2
    while i < len(path):
        if isinstance(path[i], str):
            how, i = path[i], i + 1
            continue
        if how == 'L':
            out.append((path[i], path[i + 1]))
            i += 2
        elif how in ('ARC', 'CARC'):
            a = path[i] if abs(path[i]) <= 360 else path[i] / 10                 # the fill of a plane has tenths of a degree
            out += _arc(out[-1], (path[i + 1], path[i + 2]), a)
            i += 3
        elif how == 'C':
            out += _bezier(out[-1], *(tuple(path[i + k:i + k + 2]) for k in (0, 2, 4)))
            i += 6
        else:
            raise ValueError(f'unknown path command {how!r}')
    return out


def rings(path):
    """[[point]] of a path field that may hold one polygon or several"""
    return [points(p) for p in (path if path and isinstance(path[0], list) else [path]) if len(p) > 2]


def _area(pts):
    if len(pts) < 3:
        return Polygon()
    g = Polygon(pts)
    return g if g.is_valid else unary_union([p for p in getattr(make_valid(g), 'geoms', [make_valid(g)]) if p.geom_type in ('Polygon', 'MultiPolygon')])


def _polygons(g):
    return [p for p in getattr(g, 'geoms', [g]) if p.geom_type == 'Polygon' and not p.is_empty]


def _even_odd(rs):
    g = Polygon()
    for r in rs:
        g = g.symmetric_difference(_area(r))
    return g


def pad_shape(d):
    """a pad's shape around its own middle, not turned"""
    k = d['padType']
    if k == 'POLYGON':
        return _area(points(d['path']))
    w, h = d['width'], d['height']
    if k == 'ELLIPSE':
        return affine_transform(Point(0, 0).buffer(1, quad_segs=16), [w / 2, 0, 0, h / 2, 0, 0])
    r = min(w, h) / 2 if k == 'OVAL' else min(d.get('radius') or 0, w / 2, h / 2)
    g = box(-w / 2, -h / 2, w / 2, h / 2)
    if r > 0:
        a, b = w / 2 - r, h / 2 - r
        g = (box(-a, -b, a, b) if a > 0 and b > 0 else LineString([(-a, -b), (a, b)]) if a > 0 or b > 0 else Point(0, 0)).buffer(r, quad_segs=9)
    return g


class Place:
    """Where a part puts what its footprint holds."""

    def __init__(self, x=0.0, y=0.0, angle=0.0, bottom=False):
        self.x, self.y, self.angle, self.bottom = x, y, angle, bottom
        a = math.radians(angle)
        self.c, self.s = math.cos(a), math.sin(a)

    def at(self, x, y):
        if self.bottom:
            y = -y                                                              # a part on the bottom is turned over about its own x axis
        return self.x + x * self.c - y * self.s, self.y + x * self.s + y * self.c

    def turned(self, angle):
        return self.angle + (-angle if self.bottom else angle)

    def layer(self, l):
        return {TOP: BOTTOM, BOTTOM: TOP}.get(l, l) if self.bottom else l


# ---- the board
Copper = collections.namedtuple('Copper', 'id net layer width points arc')      # one LINE, ARC or POLY; points in mil
PadAt = collections.namedtuple('PadAt', 'part num net x y angle layer flip pad')           # part: component id, '' for a pad that stands alone


class Source:
    """What an .epcb2 says, in its own units."""

    def __init__(self, path):
        self.path = board_file(path)
        self.text = self.path.read_text(encoding='utf-8')
        self.docs = documents(self.text)
        boards = [d for d in self.docs if d.type == 'PCB']
        if len(boards) != 1:
            raise ValueError(f'{self.path}: {len(boards)} boards in this file, not one')
        self.doc = doc = boards[0]
        self.devices = {d.uuid: d for d in self.docs if d.type == 'DEVICE'}
        self.prints = {d.uuid: d for d in self.docs if d.type == 'FOOTPRINT'}
        self.odd = collections.Counter()                                        # what is on copper and not understood
        self._layers()
        self.nets = sorted({json.loads(r.id)[1] if r.id.startswith('[') else r.id for _, r in doc.live.values() if r.type == 'NET'} - {''})
        self.copper = [c for r in doc.all('LINE', 'ARC', 'POLY') if (c := self._copper(r))]
        self.vias = doc.all('VIA')
        self.blind = sum(v.body.get('viaType') == 'BLIND' for v in self.vias)
        self._parts()
        self._edges()

    def _layers(self):
        used = [r.body.get('layerId', json.loads(r.id)[1]) for r in self.doc.all('LAYER') if r.body.get('use')]
        phys = {json.loads(r.id)[1]: r.body for r in self.doc.all('LAYER_PHYS')}
        inner = sorted((l for l in used if l in INNER), key=lambda l: (phys.get(l, {}).get('zIndex') or 0, l))
        self.stack = [TOP] + inner + [BOTTOM]                                   # copper from top to bottom
        self.name = dict(zip(self.stack, ['F.Cu'] + [f'In{i + 1}.Cu' for i in range(len(inner))] + ['B.Cu']))
        self.code = {v: k for k, v in self.name.items()}
        self.phys = phys
        self.planes = {r.body.get('layerId', json.loads(r.id)[1]) for r in self.doc.all('LAYER') if r.body.get('layerType') == 'PLANE'} & set(inner)

    def _copper(self, r):
        b = r.body
        if b['layerId'] not in self.name or not b.get('width'):
            return None
        arc = None
        if r.type == 'LINE':
            pts = [(b['startX'], b['startY']), (b['endX'], b['endY'])]
        elif r.type == 'ARC':
            p, q = (b['startX'], b['startY']), (b['endX'], b['endY'])
            pts, arc = [p] + _arc(p, q, b['angle']), b['angle']
        else:
            pts = points(b['path'])
        return Copper(r.id, b.get('netName') or '', b['layerId'], b['width'], pts, arc)

    def _parts(self):
        """parts {component id: (ref, value, Place)}, pads, drawings [(Record, Place, component id)] of the board and its parts"""
        attrs = collections.defaultdict(dict)
        for r in self.doc.all('ATTR'):
            attrs[r.body.get('parentId')][r.body['key']] = r.body.get('value')
        nets = {}
        for r in self.doc.all('PAD_NET'):
            _, part, num, pad = json.loads(r.id)
            nets[part, pad] = nets[part, None, num] = r.body.get('padNet') or ''
        self.parts, self.pads, self.missing = {}, [], []
        self.drawings = [(r, Place(), None) for r in self.doc.all('FILL', 'REGION', 'STRING', 'IMAGE', 'TEARDROP')]
        for r in self.doc.all('PAD'):
            b = r.body
            self.pads.append(PadAt('', b['num'], b.get('netName') or '', b['centerX'], b['centerY'], b['padAngle'], b['layerId'], False, b))
        for c in self.doc.all('COMPONENT'):
            a, b = attrs[c.id], c.body
            place = Place(b['x'], b['y'], b.get('angle') or 0.0, b['layerId'] == BOTTOM)
            ref = a.get('Designator') or c.id
            value = a.get('Value') or a.get('Name') or ''
            if not value and b.get('attrs', {}).get('DeviceName'):
                value = json.loads(b['attrs']['DeviceName']).get('name') or ''
            self.parts[c.id] = ref, value, place
            fp = self.prints.get(a.get('Footprint')) or self.prints.get(self._device(a, b).get('Footprint'))
            if fp is None:
                self.missing.append(ref)
                self.odd[f'{ref}: footprint not in the file'] += 1
                continue
            for r in fp.all('PAD'):
                p = r.body
                net = nets.get((c.id, r.id), nets.get((c.id, None, p['num']), ''))
                self.pads.append(PadAt(c.id, p['num'], net, *place.at(p['centerX'], p['centerY']), place.turned(p['padAngle']), place.layer(p['layerId']),
                                       place.bottom, p))
            self.drawings += [(r, place, c.id) for r in fp.all('LINE', 'ARC', 'POLY', 'FILL', 'REGION', 'STRING', 'IMAGE', 'VIA')]

    def _device(self, attrs, body):
        """attributes of the part's device: a part names its own footprint only where that is not the device's"""
        ident = attrs.get('Device')
        if ident not in self.devices:
            try:
                ident = json.loads((body.get('attrs') or {}).get('DeviceName') or '{}').get('uuid')
            except ValueError:
                return {}
        doc = self.devices.get(ident)
        return next((r.body.get('attributes') or {} for r in doc.all('META')), {}) if doc else {}

    def _edges(self):
        """outline and slots as rings and open lines"""
        self.edge, loose = [], []
        for r in self.doc.all('BOARD', 'POLY', 'LINE', 'ARC'):
            b = r.body
            if r.type == 'BOARD':
                self.edge += rings(b['path'])
            elif b['layerId'] == OUTLINE or b.get('polyType') == 'BOARD_OUTLINE':
                if r.type == 'POLY':
                    pts = points(b['path'])
                    self.edge.append(pts)
                    if math.dist(pts[0], pts[-1]) >= 0.01 and b.get('polyType') == 'BOARD_OUTLINE':
                        loose.append(pts)
                else:
                    p, q = (b['startX'], b['startY']), (b['endX'], b['endY'])
                    self.edge.append([p, q] if r.type == 'LINE' else [p] + _arc(p, q, b['angle']))
        # an outline drawn as several pieces: ends that all but meet are one point; a piece that meets no other is a ring left open
        ends = []
        for pts in self.edge:
            for i in (0, -1):
                at = next((q for q in ends if math.dist(q, pts[i]) < 0.2), None)
                if at is None:
                    ends.append(tuple(pts[i]))
                else:
                    pts[i] = at
        used = collections.Counter(tuple(pts[i]) for pts in self.edge if tuple(pts[0]) != tuple(pts[-1]) for i in (0, -1))
        for pts in loose:
            if used[tuple(pts[0])] == used[tuple(pts[-1])] == 1:
                pts.append(pts[0])

    def rules(self):
        """the board's default rules in mm: clearance, width, min_width, via, drill; what the file does not say is left out"""
        out = {}
        for r in self.doc.all('RULE'):
            kind, c = json.loads(r.id)[1], r.body.get('ruleContext') or {}
            if r.body.get('ruleState') != 'DEFAULT':
                continue
            if kind == 'SAFE' and c.get('safeSpacing'):
                rows = c['safeSpacing'][0]['content']                           # track, pads, vias come first
                out['clearance'] = max(v for row in rows[:6] for v in row) * MIL
            elif kind == 'TRACK' and c.get('track', {}).get('content'):
                t = c['track']['content'][0]
                out['width'], out['min_width'] = t['stroDef'] * MIL, t['stroMin'] * MIL
            elif kind == 'RADIUS':
                out['via'], out['drill'] = 2 * c['defRadius'] * MIL, 2 * c['defInner'] * MIL
            elif kind == 'OTHER' and c.get('holeClearance'):
                out['hole_gap'] = c['holeClearance'] * MIL
        return {k: round(v, 4) for k, v in out.items()}


def _mm(x, y):
    return x * MIL, -y * MIL


def _shape_mm(g):
    return affine_transform(g, [MIL, 0, 0, -MIL, 0, 0])


def _pad_copper(p):
    """shape of a pad on the board, in mil"""
    own = [p.pad['defaultPad']] + [s['pad'] for s in p.pad.get('specialPad') or ()]
    x, y = p.pad['centerX'], p.pad['centerY']                   # a polygon's points count from the footprint's origin, not from the pad's middle
    g = max((affine_transform(pad_shape(d), [1, 0, 0, 1, -x, -y]) if d['padType'] == 'POLYGON' else pad_shape(d) for d in own), key=lambda g: g.area)
    a = math.radians(p.angle)
    m = -1 if p.flip else 1                                     # upside down in the pad's own frame, see turned()
    return affine_transform(g, [math.cos(a), -m * math.sin(a), math.sin(a), m * math.cos(a), p.x, p.y])


# ---- to KiCad
_LAYER_IDS = [('B.Mask', 3), ('F.Mask', 1), ('B.Paste', 15), ('F.Paste', 13), ('B.SilkS', 7), ('F.SilkS', 5), ('Edge.Cuts', 25), ('Margin', 27),
              ('B.CrtYd', 29), ('F.CrtYd', 31), ('B.Fab', 33), ('F.Fab', 35)]


def _q(s):
    return '"' + str(s).replace('\\', '\\\\').replace('"', '\\"').replace('\n', ' ') + '"'


def _n(v):
    return f'{v:.6f}'.rstrip('0').rstrip('.') if abs(v) >= 5e-7 else '0'


def _xy(pts):
    return ' '.join(f'(xy {_n(x)} {_n(y)})' for x, y in pts)


def _keyhole(g):
    """outline of a polygon with its holes joined to it by cuts, as KiCad stores fills"""
    ring = list(g.exterior.coords)[:-1]
    for h in sorted((list(i.coords)[:-1] for i in g.interiors), key=lambda h: min(h)):
        k = min(range(len(h)), key=lambda i: h[i])
        x, y = h[k]
        best = None
        for i, (a, b) in enumerate(zip(ring, ring[1:] + ring[:1])):
            if min(a[1], b[1]) <= y <= max(a[1], b[1]):
                xs = [a[0] + (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1])] if a[1] != b[1] else [a[0], b[0]]
                for c in xs:
                    if c <= x and (best is None or c > best[0]):
                        best = c, i
        if best is None:                                        # cannot be: a hole lies inside
            continue
        c, i = best
        ring = ring[:i + 1] + [(c, y)] + h[k:] + h[:k + 1] + [(c, y)] + ring[i + 1:]
    return ring


class _Writer:
    def __init__(self, src):
        self.s = src
        nets = sorted(set(src.nets) | {p.net for p in src.pads} | {c.net for c in src.copper} - {''})
        self.net = {n: i for i, n in enumerate([''] + [n for n in nets if n])}
        self.out = []
        self.cuts = [[_mm(*q) for q in r] for r in src.edge]
        self.solid = collections.defaultdict(list)              # layer -> [(net, shape in mm)] of all copper, for fills that are missing
        self.holes = []                                         # (net, shape) of all holes

    def ref(self, net):
        return f'(net {self.net.get(net, 0)})'

    def pad_ref(self, net):
        return f' (net {self.net[net]} {_q(net)})' if net else ''

    def write(self):
        s = self.s
        body = []
        for c in s.copper:
            body += self._track(c)
        for v in s.vias:
            body.append(self._via(v.body, v.body.get('netName') or ''))
        parts = self._footprints()
        self._drawings(body)
        board = self._board()
        zones = self._zones(board)
        for ring in self.cuts:
            closed = math.dist(ring[0], ring[-1]) < CLOSE
            if closed and len(ring) > 3:
                body.append(f'(gr_poly (pts {_xy(ring[:-1])}) (stroke (width 0.05) (type solid)) (fill no) (layer "Edge.Cuts"))')
            else:
                body += [f'(gr_line (start {_n(a[0])} {_n(a[1])}) (end {_n(b[0])} {_n(b[1])}) (stroke (width 0.05) (type solid)) (layer "Edge.Cuts"))'
                         for a, b in zip(ring, ring[1:])]
        return '\n'.join(self._head() + parts + body + zones) + '\n)\n'

    def _head(self):
        s = self.s
        names = [s.name[l] for l in s.stack]
        ids = [0] + [4 + 2 * i for i in range(len(names) - 2)] + [2]
        lays = [f'({i} {_q(n)} signal)' for i, n in zip(ids, names)] + [f'({i} {_q(n)} user)' for n, i in _LAYER_IDS]
        stack, total = [], 0.0
        order = sorted((l for l in s.phys if l in s.name or l >= 361), key=lambda l: s.phys[l].get('zIndex') or 0)
        k = 0
        for l in order:
            th = (s.phys[l].get('thickness') or 0) * MIL
            total += th
            if l in s.name:
                stack.append(f'(layer {_q(s.name[l])} (type "copper") (thickness {_n(th or 0.035)}))')
            elif stack and len(stack) < 2 * len(names) - 1:
                k += 1
                stack.append(f'(layer "dielectric {k}" (type "core") (thickness {_n(th)}) (material {_q(s.phys[l].get("material") or "FR4")}) '
                             f'(epsilon_r {s.phys[l].get("permittivity") or 4.5}) (loss_tangent {s.phys[l].get("lossTangent") or 0.02}))')
        good = len(stack) == 2 * len(names) - 1 and 0.2 < total < 8
        return (['(kicad_pcb (version 20241229) (generator "pcb_fast_route") (generator_version "9.0")',
                 f'(general (thickness {_n(total if good else 1.6)}))', '(paper "A4")', '(layers ' + ' '.join(lays) + ')',
                 '(setup ' + ('(stackup ' + ' '.join(stack) + ') ' if good else '') + '(pad_to_mask_clearance 0))']
                + [f'(net {i} {_q(n)})' for n, i in self.net.items()])

    def _track(self, c):
        lay, w = self.s.name[c.layer], c.width * MIL
        pts = [_mm(*q) for q in c.points]
        self.solid[c.layer].append((c.net, LineString(pts).buffer(w / 2)))
        tail = f'(width {_n(w)}) (layer {_q(lay)}) {self.ref(c.net)})'
        if c.arc:
            m = _mm(*_arc(c.points[0], c.points[-1], c.arc, abs(c.arc) / 2)[0])
            return [f'(arc (start {_n(pts[0][0])} {_n(pts[0][1])}) (mid {_n(m[0])} {_n(m[1])}) (end {_n(pts[-1][0])} {_n(pts[-1][1])}) {tail}']
        return [f'(segment (start {_n(a[0])} {_n(a[1])}) (end {_n(b[0])} {_n(b[1])}) {tail}' for a, b in zip(pts, pts[1:]) if math.dist(a, b) > 1e-6]

    def _via(self, b, net, place=None):
        x, y = _mm(*(place or Place()).at(b['centerX'], b['centerY']))
        size, drill = b['viaDiameter'] * MIL, b['holeDiameter'] * MIL
        for l in self.s.stack:
            self.solid[l].append((net, Point(x, y).buffer(size / 2)))
        if b.get('viaType') == 'BLIND':
            self.s.odd['blind or buried via, read as a through via'] += 1
        return f'(via (at {_n(x)} {_n(y)}) (size {_n(size)}) (drill {_n(drill)}) (layers "F.Cu" "B.Cu") {self.ref(net)})'

    def _pad(self, p, fx=0.0, fy=0.0, frot=0.0):
        """one pad of a footprint at (fx, fy, frot), KiCad's frame"""
        s, d = self.s, p.pad
        g = _shape_mm(_pad_copper(p))
        x, y = _mm(p.x, p.y)
        a = p.angle % 360
        hole = d.get('hole')
        hole = hole if hole and hole.get('width') and hole.get('height') else None
        multi = p.layer == MULTI
        lays = s.stack if multi else [p.layer]
        for l in lays:
            self.solid[l].append((p.net, g))
        k = d['defaultPad']
        size, extra = (k.get('width', 0) * MIL, k.get('height', 0) * MIL), ''
        kind = {'RECT': 'rect', 'OVAL': 'oval', 'ELLIPSE': 'circle'}.get(k['padType'], 'custom')
        if k['padType'] == 'RECT' and k.get('radius'):
            kind, extra = 'roundrect', f" (roundrect_rratio {_n(min(0.5, k['radius'] / max(1e-9, min(k['width'], k['height']))))})"
        if kind == 'circle' and abs(size[0] - size[1]) > 1e-6 or d.get('specialPad'):
            kind = 'custom'
        off = Place(0, 0, p.angle).at(d.get('padOffsetX') or 0, (d.get('padOffsetY') or 0) * (-1 if p.flip else 1)) if hole else (0, 0)
        if math.hypot(*off) > 0.01:                                             # the hole is not in the middle of the copper
            x, y = _mm(p.x + off[0], p.y + off[1])
            kind = 'custom'
        if kind == 'custom':
            if not g.covers(Point(x, y)) and not hole:
                q = g.representative_point()
                x, y = q.x, q.y
            r = max(0.02, 0.7 * g.boundary.distance(Point(x, y))) if g.covers(Point(x, y)) else 0.02
            size, a = (2 * r, 2 * r), 0.0
        rel = math.radians(-frot)                                                # KiCad: v downward, angles still counter-clockwise
        u, v = x - fx, y - fy
        u, v = u * math.cos(rel) + v * math.sin(rel), -u * math.sin(rel) + v * math.cos(rel)
        if kind == 'custom':
            ps = [' '.join(f'(xy {_n(qx - x)} {_n(qy - y)})' for qx, qy in _keyhole(q)) for q in _polygons(g)]
            extra = ' (options (clearance outline) (anchor circle)) (primitives ' + ' '.join(f'(gr_poly (pts {q}) (width 0) (fill yes))' for q in ps) + ')'
        drill, what = '', 'smd'
        if hole:
            w, h = hole['width'] * MIL, hole['height'] * MIL
            what = 'thru_hole' if d.get('plated', True) else 'np_thru_hole'
            if hole['holeType'] == 'ROUND' or abs(w - h) < 1e-6:
                drill = f' (drill {_n(w)})'
                self.holes.append((p.net, Point(x, y).buffer(w / 2)))
            else:
                t = p.angle + (d.get('relativeAngle') or 0) * (-1 if p.flip else 1)                     # of the slot, on the board
                c, e = (max(w, h) - min(w, h)) / 2 * math.cos(math.radians(t)), (max(w, h) - min(w, h)) / 2 * math.sin(math.radians(t))
                self.holes.append((p.net, LineString([(x - c, y + e), (x + c, y - e)]).buffer(min(w, h) / 2)))
                if round((t - a) / 90) % 2:
                    w, h = h, w
                drill = f' (drill oval {_n(w)} {_n(h)})'
        if multi:
            names = '"*.Cu" "*.Mask"'
        elif p.layer == BOTTOM:
            names = '"B.Cu" "B.Mask" "B.Paste"'
        else:
            names = '"F.Cu" "F.Mask" "F.Paste"' if p.layer == TOP else _q(s.name.get(p.layer, 'F.Cu'))
        return (f'(pad {_q(p.num)} {what} {kind} (at {_n(u)} {_n(v)} {_n(a)}) (size {_n(size[0])} {_n(size[1])}){drill} (layers {names})'
                f'{extra}{self.pad_ref(p.net) if what != "np_thru_hole" else ""})')

    def _footprints(self):
        s, by = self.s, collections.defaultdict(list)
        for p in s.pads:
            by[p.part].append(p)
        out, self.lumps = [], collections.defaultdict(list)
        for r, place, cid in s.drawings:                                         # copper drawn inside footprints
            if cid:
                self._part_copper(r, place, cid)
        for cid, (ref, value, place) in s.parts.items():
            x, y = _mm(place.x, place.y)
            lay = 'B' if place.bottom else 'F'
            pads = [self._pad(p, x, y, place.angle) for p in by.pop(cid, [])]
            pads += [self._lump(net, l, g, x, y, place.angle) for net, l, g in self.lumps.pop(cid, [])]
            mirror = ' (justify mirror)' if place.bottom else ''
            out.append(f'(footprint "easyeda:{cid}" (layer "{lay}.Cu") (at {_n(x)} {_n(y)} {_n(place.angle % 360)})\n'
                       f' (property "Reference" {_q(ref)} (at 0 0 0) (layer "{lay}.Fab") (effects (font (size 0.8 0.8) (thickness 0.12)){mirror}))\n'
                       f' (property "Value" {_q(value)} (at 0 1 0) (layer "{lay}.Fab") (effects (font (size 0.8 0.8) (thickness 0.12)){mirror}))\n'
                       + ''.join(f' {q}\n' for q in pads) + ')')
        for i, p in enumerate(q for ps in by.values() for q in ps):             # pads that stand alone
            x, y = _mm(p.x, p.y)
            out.append(self._lone(f'P{i + 1}', x, y, self._pad(p, x, y)))
        return out

    @staticmethod
    def _lone(ref, x, y, pad):
        return (f'(footprint "easyeda:pad" (layer "F.Cu") (at {_n(x)} {_n(y)}) (attr exclude_from_pos_files exclude_from_bom)\n'
                f' (property "Reference" {_q(ref)} (at 0 0 0) (layer "F.Fab") (hide yes) (effects (font (size 0.8 0.8) (thickness 0.12))))\n {pad})')

    def _lump(self, net, layer, g, fx, fy, frot):
        """solid copper that is no track: a pad without a number"""
        self.solid[layer].append((net, g))
        q = g.representative_point()
        r = max(0.01, 0.7 * g.boundary.distance(q))
        rel = math.radians(-frot)
        u, v = q.x - fx, q.y - fy
        u, v = u * math.cos(rel) + v * math.sin(rel), -u * math.sin(rel) + v * math.cos(rel)
        ps = ' '.join(f'(gr_poly (pts {_xy((a - q.x, b - q.y) for a, b in _keyhole(k))}) (width 0) (fill yes))' for k in _polygons(g))
        return (f'(pad "" smd custom (at {_n(u)} {_n(v)} 0) (size {_n(2 * r)} {_n(2 * r)}) (layers {_q(self.s.name[layer])}) '
                f'(options (clearance outline) (anchor circle)) (primitives {ps}){self.pad_ref(net)})')

    def _part_copper(self, r, place, cid):
        b = r.body
        l = place.layer(b.get('layerId', MULTI))
        if r.type == 'VIA':
            x, y = _mm(*place.at(b['centerX'], b['centerY']))
            self.lumps[cid] += [(self._under(cid, l, Point(x, y)), l, Point(x, y).buffer(b['viaDiameter'] * MIL / 2)) for l in self.s.stack]
            self.holes.append(('', Point(x, y).buffer(b['holeDiameter'] * MIL / 2)))
        elif r.type in ('FILL', 'REGION') or l not in self.s.name and l != OUTLINE:
            return                                                               # _drawings()
        elif r.type in ('STRING', 'IMAGE'):
            self.s.odd[f'{r.type.lower()} on a copper layer'] += 1
        else:
            pts = (points(b['path']) if r.type == 'POLY' else [(b['startX'], b['startY']), (b['endX'], b['endY'])] if r.type == 'LINE' else
                   [(b['startX'], b['startY'])] + _arc((b['startX'], b['startY']), (b['endX'], b['endY']), b['angle']))
            pts = [_mm(*place.at(*q)) for q in pts]
            if l == OUTLINE:
                self.cuts.append(pts)
            elif b.get('width'):
                g = LineString(pts).buffer(b['width'] * MIL / 2)
                self.lumps[cid].append((self._under(cid, l, g), l, g))

    def _under(self, cid, layer, g):
        """net of the pad of this part that the copper touches"""
        for p in self.s.pads:
            if p.part == cid and p.layer in (layer, MULTI) and p.net and _shape_mm(_pad_copper(p)).intersects(g):
                return p.net
        return ''

    def _drawings(self, body):
        """fills, slots, keep-out regions of the board and of its parts"""
        n = 0
        for r, place, cid in self.s.drawings:
            b = r.body
            if r.type in ('TEARDROP', 'VIA', 'LINE', 'ARC', 'POLY'):
                continue
            l = place.layer(b.get('layerId'))
            if r.type in ('STRING', 'IMAGE'):
                if l in self.s.name and not cid:
                    self.s.odd[f'{r.type.lower()} on a copper layer'] += 1
                continue
            shapes = [_area([_mm(*place.at(*q)) for q in ring]) for ring in rings(b['path'])]
            shapes = [g for g in shapes if not g.is_empty]
            if r.type == 'REGION':
                if b.get('regionType', 'PROHIBIT') == 'PROHIBIT' and shapes:
                    body += self._keepout(shapes[0], l, b.get('prohibitType') or ())
            elif l == MULTI:                                                     # a slot through the board
                for g in shapes:
                    self.holes.append(('', g))
                    c = g.centroid
                    r0 = math.sqrt(g.area / math.pi)
                    if g.symmetric_difference(c.buffer(r0)).area < 0.03 * g.area:
                        n += 1
                        body.append(self._lone(f'H{n}', c.x, c.y, f'(pad "" np_thru_hole circle (at 0 0) (size {_n(2 * r0)} {_n(2 * r0)}) '
                                                                  f'(drill {_n(2 * r0)}) (layers "*.Cu" "*.Mask"))'))
                    else:
                        self.cuts.append(list(g.exterior.coords))
            elif l in self.s.name:
                for g in shapes:
                    q = g.centroid
                    net = b.get('netName') or (self._under(cid, l, g) if cid else '')
                    n += 1
                    body.append(self._lone(f'F{n}', q.x, q.y, self._lump(net, l, g, q.x, q.y, 0.0)))

    def _keepout(self, g, l, no):
        if l not in self.s.name and l != MULTI:
            return []
        lays = '"*.Cu"' if l == MULTI else _q(self.s.name[l])
        say = lambda *k: 'not_allowed' if set(k) & set(no) else 'allowed'
        return [f'(zone (net 0) (net_name "") (layers {lays}) (hatch edge 0.5) (connect_pads (clearance 0)) (min_thickness 0.1) '
                f'(keepout (tracks {say("TRACK")}) (vias {say("VIA")}) (pads allowed) (copperpour {say("COPPER", "FILL", "PLANE")}) '
                f'(footprints {say("COMPONENT")})) (fill (thermal_gap 0.3) (thermal_bridge_width 0.3)) (polygon (pts {_xy(p.exterior.coords[:-1])})))'
                for p in _polygons(g)]

    def _board(self):
        """the board's area in mm, without its cut-outs"""
        lines = [LineString(r) for r in self.cuts if len(r) > 1]
        faces = sorted((Polygon(p.exterior) for p in polygonize(unary_union(lines))) if lines else (), key=lambda p: -p.area)
        if not faces:
            return Polygon()
        return faces[0].difference(unary_union([p for p in faces[1:] if faces[0].covers(p.representative_point())] or [Polygon()]))

    def _zones(self, board):
        s, out = self.s, []
        gap = s.rules().get('clearance', 0.2)
        poured = {json.loads(r.id)[1]: r.body for r in s.doc.all('POURED')}
        done = collections.defaultdict(list)                                    # layer -> fills of zones that come first
        for r in sorted(s.doc.all('POUR'), key=lambda r: r.body.get('order') or 0):
            b = r.body
            if b['layerId'] not in s.name:
                continue
            area = _area([_mm(*q) for q in rings(b['path'])[0]])
            if r.id in poured:
                fill = unary_union([_shape_mm(g) for g in map(_poured, poured[r.id].get('pourFill') or ()) if not g.is_empty])
            else:
                fill = self._pour(area, b['layerId'], b['netName'], board, gap, done[b['layerId']], b.get('keepIsland'))
            done[b['layerId']].append((b['netName'], area))
            out.append(self._zone(b['netName'], b['layerId'], area, fill, gap, b.get('order') or 0))
        for r in s.doc.all('LAYER_FILL'):                                       # an inner layer that is a plane
            l = json.loads(r.id)[1]
            for f in r.body.get('fill') or ():
                if l in s.name and f.get('netName'):
                    area = unary_union([_area([_mm(*q) for q in ring]) for ring in rings(f['path'])]) if f.get('path') else board
                    out.append(self._zone(f['netName'], l, area, self._pour(area, l, f['netName'], board, gap, [], True), gap, 0))
        return out

    def _pour(self, area, layer, net, board, gap, before, islands):
        """our own filling of a pour that EasyEDA has not filled, close to what it will be; no thermal spokes"""
        g = area.intersection(board.buffer(-max(gap, 0.2))) if not board.is_empty else area
        cut = [q.buffer(gap) for n, q in self.solid[layer] if n != net or not n]
        cut += [q.buffer(max(gap, 0.2)) for n, q in self.holes if n != net or not n]
        cut += [a.buffer(gap) for n, a in before if n != net]
        g = g.difference(unary_union(cut)) if cut else g
        g = g.buffer(-0.05).buffer(0.05, join_style='mitre')
        if not islands:
            own = unary_union([q for n, q in self.solid[layer] if n == net] or [Polygon()])
            g = unary_union([p for p in _polygons(g) if p.intersects(own)] or [Polygon()])
        return g

    def _zone(self, net, layer, area, fill, gap, order):
        lay = _q(self.s.name[layer])
        area = max(_polygons(area), key=lambda p: p.area, default=None)
        if area is None:
            return ''
        return (f'(zone {self.ref(net)} (net_name {_q(net)}) (layer {lay}) (hatch edge 0.5) (priority {max(0, 1000 - int(order))}) '
                f'(connect_pads (clearance {_n(gap)})) (min_thickness 0.1) (filled_areas_thickness no) '
                f'(fill yes (thermal_gap {_n(gap)}) (thermal_bridge_width 0.25)) (polygon (pts {_xy(area.exterior.coords[:-1])}))\n'
                + ''.join(f' (filled_polygon (layer {lay}) (pts {_xy(_keyhole(p))}))\n' for p in _polygons(fill)) + ')')


def _poured(f):
    """shape of one piece of a filled pour, mil.  The file has them in 10 mil."""
    rs = [[(x * 10, y * 10) for x, y in points(p)] for p in f['path'] if len(p) > 3]
    g = _even_odd([r for r in rs if len(r) > 2]) if f.get('fill') else Polygon()
    if f.get('strokeWidth'):
        g = unary_union([g] + [LineString(r).buffer(f['strokeWidth'] * 5) for r in rs if len(r) > 1])
    return g


def to_kicad(path):
    """text of a .kicad_pcb with the same copper, parts, outline and pours"""
    return _Writer(path if isinstance(path, Source) else Source(path)).write()


def board_text(path):
    """text of a .kicad_pcb, read or made from an EasyEDA board"""
    if is_easyeda(path):
        return to_kicad(path)
    with open(path, encoding='utf-8') as f:
        return f.read()


# ---- back
def _same(a, b):
    return abs(a[0] - b[0]) < CLOSE and abs(a[1] - b[1]) < CLOSE


def write_back(source, kicad_text, out):
    """Write a copy of the EasyEDA board `source` with the tracks and vias of the KiCad board that was made from it.
    Returns {'tracks': [gone, new], 'vias': [gone, new], 'pours': pours to rebuild}."""
    from .kicad_board import Board
    if pathlib.Path(out).suffix.lower() != '.epcb2':
        raise ValueError(f'{out}: write an .epcb2; it takes the place of the one in the pcb folder of the project')
    src = source if isinstance(source, Source) else Source(source)
    if src.missing:
        raise ValueError(f'no footprint in the file for {", ".join(src.missing)}: tracks could run into their pads')
    was, now = Board(src.path, to_kicad(src)), Board(src.path, kicad_text)
    where = lambda b: sorted((p.ref, p.num, p.net, round(p.x, 2), round(p.y, 2)) for p in b.pads)
    if len(was.pads) != len(now.pads) or any(math.dist(a[3:], b[3:]) > 0.02 or a[:3] != b[:3] for a, b in zip(where(was), where(now))):
        raise ValueError('parts or nets of the KiCad board are not those of the EasyEDA board: only tracks and vias can be carried back')
    missing = {t.layer for t in now.tracks} - set(src.code)
    if missing:
        raise ValueError(f'tracks on layers that the EasyEDA board does not have: {missing}')

    ends = lambda t: (t.line.coords[0], t.line.coords[-1])
    left = collections.defaultdict(list)                                        # of the new board, not yet found in the old one
    for t in now.tracks:
        left[t.net, t.layer].append(t)

    def take(net, layer, width, line):
        """is this piece still there?  If so it is used up"""
        p, q = line.coords[0], line.coords[-1]
        for t in left[net, layer]:
            a, b = ends(t)
            if abs(t.width - width) < 1e-3 and (_same(a, p) and _same(b, q) or _same(a, q) and _same(b, p)) and t.line.interpolate(
                    0.5, normalized=True).distance(line) < 0.01:
                left[net, layer].remove(t)
                return True
        return False
    gone, new, changed = [], [], []
    count = {'tracks': [0, 0], 'vias': [0, 0], 'pours': 0}
    for c in src.copper:
        pts = [_mm(*q) for q in c.points]
        name = src.name[c.layer]
        pieces = [LineString(pts)] if c.arc else [LineString(q) for q in zip(pts, pts[1:]) if math.dist(*q) > 1e-6]
        kept = [take(c.net, name, c.width * MIL, k) for k in pieces]
        if all(kept):
            continue
        gone.append(c.id)
        count['tracks'][0] += kept.count(False)
        for k, there in zip(pieces, kept):
            if there:                                                           # a polyline that lost a part goes on as single lines
                new += _lines(c.net, c.layer, c.width, [(x / MIL, -y / MIL) for x, y in k.coords])
            else:
                changed.append((c.layer, c.net, k.buffer(c.width * MIL / 2)))
    rest = list(now.vias)
    for v in src.vias:
        b = v.body
        x, y = _mm(b['centerX'], b['centerY'])
        same = next((q for q in rest if q.net == (b.get('netName') or '') and _same((q.x, q.y), (x, y)) and abs(q.size - b['viaDiameter'] * MIL) < 2e-3
                     and abs(q.drill - b['holeDiameter'] * MIL) < 2e-3), None)
        if same:
            rest.remove(same)
            continue
        gone.append(v.id)
        count['vias'][0] += 1
        changed += [(l, b.get('netName') or '', Point(x, y).buffer(b['viaDiameter'] * MIL / 2)) for l in src.stack]
    for ts in left.values():
        for t in ts:
            count['tracks'][1] += 1
            changed.append((src.code[t.layer], t.net, t.line.buffer(t.width / 2)))
            new += _lines(t.net, src.code[t.layer], t.width / MIL, [(x / MIL, -y / MIL) for x, y in t.line.coords])
    rule = next((v.body['ruleName'] for v in src.vias if v.body.get('viaType') == 'NORMAL'), 'viaSize')
    for v in rest:
        if len(v.layers) < len(now.layers):
            raise ValueError('blind and buried vias cannot be carried back')
        count['vias'][1] += 1
        changed += [(l, v.net, Point(v.x, v.y).buffer(v.size / 2)) for l in src.stack]
        new.append(('VIA', {'partitionId': '', 'groupId': 0, 'netName': v.net, 'ruleName': rule, 'centerX': _r(v.x / MIL), 'centerY': _r(-v.y / MIL),
                            'holeDiameter': _r(v.drill / MIL), 'viaDiameter': _r(v.size / MIL), 'viaType': 'NORMAL', 'topSolderExpansion': None,
                            'bottomSolderExpansion': None, 'unusedInnerLayers': [], 'locked': False, 'zIndex': -1}))
    live = src.doc.live
    dead = set(gone)
    for r in src.doc.all('TEARDROP'):                                           # EasyEDA, too, drops them with their track
        if dead & set(r.body.get('refs') or ()):
            gone.append(r.id)
    by = collections.defaultdict(list)
    for l, _, g in changed:
        by[l].append(g.buffer(0.5))
    for r in src.doc.all('POURED'):
        pour = live.get(json.loads(r.id)[1])
        if pour and pour[1].body and by[pour[1].body['layerId']]:
            area = _area([_mm(*q) for q in rings(pour[1].body['path'])[0]])
            if STRtree(by[pour[1].body['layerId']]).query(area, 'intersects').size:
                gone.append(r.id)
                count['pours'] += 1
    _append(src, out, [(live[i][1].type, i, None) for i in gone] + [(t, secrets.token_hex(8), b) for t, b in new])
    return count


def _r(v):
    return round(v, 4)


def _lines(net, layer, width, pts):
    return [('LINE', {'partitionId': '', 'groupId': 0, 'netName': net, 'layerId': layer, 'startX': _r(a[0]), 'startY': _r(a[1]), 'endX': _r(b[0]), 'endY': _r(b[1]),
                      'width': _r(width), 'locked': False, 'zIndex': -1}) for a, b in zip(pts, pts[1:]) if math.dist(a, b) >= 0.1]


def _append(src, out, records):
    """add records at the end of the board's part of the file, which is how EasyEDA itself changes and deletes"""
    lines = src.text.rstrip('\n').split('\n')
    tail = src.text[len(src.text.rstrip('\n')):]
    ticket = src.doc.ticket + 1
    dump = lambda d: json.dumps(d, ensure_ascii=False, separators=(',', ':'))
    add = [dump({'type': t, 'ticket': ticket + k, 'id': i}) + '||' + ('' if b is None else dump(b)) + '|' for k, (t, i, b) in enumerate(records)]
    at = src.doc.last
    if add and (lines[at - 1].endswith('}') or lines[at - 1].endswith('||') and not lines[at - 1].endswith('|||')):
        lines[at - 1] += '|'                                                    # | ends each record but the last of the file
        add[-1] = add[-1][:-1]
    out = pathlib.Path(out)
    if out.exists() and out.resolve() == src.path.resolve():
        shutil.copy2(out, str(out) + '.bak')
    with open(out, 'w', encoding='utf-8', newline='\n') as f:
        f.write('\n'.join(lines[:at] + add + lines[at:]) + tail)


def main(argv=None):
    a = argparse.ArgumentParser(prog='pcb_fast_route.easyeda', description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument('do', choices=('info', 'kicad', 'back'))
    a.add_argument('board', help='.epcb2, or .eprj3 of a project with one board')
    a.add_argument('kicad', nargs='?', help='for back: the .kicad_pcb made from it, with new tracks')
    a.add_argument('-o', '--out')
    a = a.parse_args(argv)
    if a.do != 'info' and not a.out:
        raise SystemExit(f'{a.do} needs -o')
    if a.do == 'back':
        if not a.kicad:
            raise SystemExit('back needs the KiCad board, too')
        c = write_back(a.board, board_text(a.kicad), a.out)
        print(f"{a.out}: tracks -{c['tracks'][0]} +{c['tracks'][1]}, vias -{c['vias'][0]} +{c['vias'][1]}; {c['pours']} pours to rebuild")
        return 0
    s = Source(a.board)
    text = to_kicad(s)
    if a.do == 'kicad':
        with open(a.out, 'w', encoding='utf-8') as f:
            f.write(text)
    print(f'{s.path}: {len(s.stack)} copper layers, {len(s.parts)} parts, {len(s.pads)} pads, {len(s.nets)} nets, '
          f'{len(s.copper)} tracks, {len(s.vias)} vias, {len(s.doc.all("POUR"))} pours')
    print('rules, mm: ' + ', '.join(f'{k} {v}' for k, v in s.rules().items()))
    for what, n in s.odd.items():
        print(f'! {what}' + (f' ({n})' if n > 1 else ''))
    return 0


if __name__ == '__main__':
    sys.exit(main())
