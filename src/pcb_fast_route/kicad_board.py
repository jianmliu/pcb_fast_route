"""Read a routed .kicad_pcb, or an EasyEDA Pro board, into plain geometry (neither program needed), and write tracks and vias back into it.

Positions are millimetres in KiCad's board frame (y downward).  Tested on files of KiCad 7 to 10.
"""
import collections
import functools
import math
import re

from shapely import make_valid
from shapely.geometry import LineString, MultiPoint, Point, Polygon, box
from shapely.ops import unary_union

from . import easyeda

_TOKEN = re.compile(r'\(|\)|"(?:[^"\\]|\\.)*"|[^\s()"]+')

Pad = collections.namedtuple('Pad', 'ref num net x y layers shape drill value plated')
Track = collections.namedtuple('Track', 'net layer width line span')
Via = collections.namedtuple('Via', 'net x y size drill layers span', defaults=(None,))


class Node(list):
    """One (...) of the file: a list of strings and Nodes, with its place in the text."""
    __slots__ = ('start', 'end')


def parse(text):
    stack, root = [], None
    for m in _TOKEN.finditer(text):
        t = m.group()
        if t == '(':
            n = Node()
            n.start = m.start()
            if stack:
                stack[-1].append(n)
            stack.append(n)
        elif t == ')':
            root = stack.pop()
            root.end = m.end()
        else:
            stack[-1].append(t[1:-1].replace('\\"', '"').replace('\\\\', '\\') if t[0] == '"' else t)
    return root


def kids(node, name):
    return [k for k in node if type(k) is Node and k and k[0] == name]


def kid(node, name):
    return next((k for k in node if type(k) is Node and k and k[0] == name), None)


def nums(node, n=2):
    return [float(v) for v in node[1:1 + n]]


def _arc(a, m, b, step=0.05):
    """Points of the arc a - m - b."""
    (ax, ay), (mx, my), (bx, by) = a, m, b
    d = 2 * (ax * (my - by) + mx * (by - ay) + bx * (ay - my))
    if abs(d) < 1e-9:
        return [a, b]
    s = [x * x + y * y for x, y in (a, m, b)]
    cx = (s[0] * (my - by) + s[1] * (by - ay) + s[2] * (ay - my)) / d
    cy = (s[0] * (bx - mx) + s[1] * (ax - bx) + s[2] * (mx - ax)) / d
    r = math.dist(a, (cx, cy))
    t0, tm, t1 = (math.atan2(y - cy, x - cx) for x, y in (a, m, b))
    sweep = (t1 - t0) % (2 * math.pi)
    if (tm - t0) % (2 * math.pi) > sweep:
        sweep -= 2 * math.pi
    n = max(2, int(abs(sweep) * r / step))
    return [a] + [(cx + r * math.cos(t0 + sweep * i / n), cy + r * math.sin(t0 + sweep * i / n)) for i in range(1, n)] + [b]


def _polygon(pts):
    p = Polygon(pts)
    return p if p.is_valid else p.buffer(0)


def _polygons(g):
    return [p for p in getattr(g, 'geoms', [g]) if p.geom_type == 'Polygon' and not p.is_empty]


class Board:
    def __init__(self, path, text=None):
        self.path = str(path)
        self.text = easyeda.board_text(path) if text is None else text
        t = self.tree = parse(self.text)
        self.layers = [k[1] for k in kid(t, 'layers') if type(k) is Node and k[1].endswith('.Cu')]
        self.layers.sort(key=lambda n: (n == 'B.Cu', n != 'F.Cu', int(re.sub(r'\D', '', n.split('_')[0]) or 0)))
        self._ids = {k[1]: k[2] for k in kids(t, 'net') if len(k) > 2}
        self._read_stackup(kid(t, 'setup'))
        self.pads, self.parts = [], collections.defaultdict(list)
        self.owner = {}                                         # small part -> owner or owner.pin, from the field "Owner"
        self.pin_type = {}                                      # (part, pad) -> (type, name) of the schematic's pin, where the file has it
        for f in kids(t, 'footprint') + kids(t, 'module'):
            self._read_footprint(f)
        self.tracks = []
        for s in kids(t, 'segment') + kids(t, 'arc'):
            a, b = tuple(nums(kid(s, 'start'))), tuple(nums(kid(s, 'end')))
            pts = _arc(a, tuple(nums(kid(s, 'mid'))), b) if s[0] == 'arc' else [a, b]
            self.tracks.append(Track(self._net(s), kid(s, 'layer')[1], nums(kid(s, 'width'), 1)[0], LineString(pts),
                                     (s.start, s.end)))
        self.vias = []
        for v in kids(t, 'via'):
            x, y = nums(kid(v, 'at'))
            lays = kid(v, 'layers')[1:]
            i, j = sorted(self.layers.index(q) for q in lays) if len(lays) == 2 else (0, len(self.layers) - 1)
            self.vias.append(Via(self._net(v), x, y, nums(kid(v, 'size'), 1)[0], nums(kid(v, 'drill'), 1)[0],
                                 tuple(self.layers[i:j + 1]), (v.start, v.end)))
        self.fills, self.keepouts = collections.defaultdict(list), []
        for z in kids(t, 'zone'):
            self._read_zone(z)
        self.edges = self._edges(t)

    # ---- reading
    def _net(self, node):
        n = kid(node, 'net')
        if n is None:
            return ''
        return n[2] if len(n) > 2 else self._ids.get(n[1], '' if n[1] == '0' else n[1])

    def _read_stackup(self, setup):
        """thickness of each copper layer and (thickness, er) of the dielectric below it, mm"""
        self.copper = {n: 0.035 if n in ('F.Cu', 'B.Cu') else 0.0175 for n in self.layers}
        self.dielectric, self.stackup_given = {}, False
        st = kid(setup, 'stackup') if setup else None
        last = None
        for l in kids(st, 'layer') if st else ():
            th = kid(l, 'thickness')
            if l[1] in self.copper:
                last = l[1]
                if th:
                    self.copper[last] = nums(th, 1)[0]
            elif last and th and 'dielectric' in l[1]:
                er = kid(l, 'epsilon_r')
                h0, e0 = self.dielectric.get(last, (0.0, 0.0))
                h, e = nums(th, 1)[0], nums(er, 1)[0] if er else 4.5
                self.dielectric[last] = (h0 + h, (e0 * h0 + e * h) / (h0 + h))
                self.stackup_given = True
        n = max(1, len(self.layers) - 1)
        for l in self.layers[:-1]:
            self.dielectric.setdefault(l, (1.53 / n if n != 3 else 0.2104, 4.4))

    def _read_footprint(self, f):
        x, y, *r = map(float, kid(f, 'at')[1:4])
        rot = math.radians(r[0]) if r else 0.0
        ca, sa = math.cos(rot), math.sin(rot)
        props = {p[1]: p[2] for p in kids(f, 'property') if len(p) > 2}
        for p in kids(f, 'fp_text'):
            props.setdefault({'reference': 'Reference', 'value': 'Value'}.get(p[1], p[1]), p[2])
        ref, value = props.get('Reference', '?'), props.get('Value', '')
        if props.get('Owner', '').strip():
            self.owner[ref] = props['Owner'].strip()
        for d in kids(f, 'pad'):
            u, v, *a = map(float, kid(d, 'at')[1:4])
            a = math.radians(a[0]) if a else 0.0                # a pad's angle is kept in the board's frame
            px, py = x + u * ca + v * sa, y - u * sa + v * ca

            def place(i, j, px=px, py=py, a=a):
                return px + i * math.cos(a) + j * math.sin(a), py - i * math.sin(a) + j * math.cos(a)
            w, h = nums(kid(d, 'size'))
            kind = d[3]
            off = kid(kid(d, 'drill') or Node(), 'offset')
            ox, oy = nums(off) if off else (0.0, 0.0)
            anchor = kid(kid(d, 'options') or Node(), 'anchor')
            if kind == 'circle' or kind == 'custom' and anchor and anchor[1] == 'circle':
                shape = Point(place(ox, oy)).buffer(w / 2)
            elif kind == 'oval':
                k, m = max(w - h, 0) / 2, max(h - w, 0) / 2
                shape = LineString([place(ox - k, oy - m), place(ox + k, oy + m + 1e-6)]).buffer(min(w, h) / 2)
            else:
                shape = Polygon([place(ox + i * w / 2, oy + j * h / 2) for i, j in ((-1, -1), (1, -1), (1, 1), (-1, 1))])
            if kind == 'custom':
                prim = kid(d, 'primitives')
                extra = [Polygon([place(*nums(q)) for q in kids(kid(g, 'pts'), 'xy')]).buffer(0)
                         for g in (kids(prim, 'gr_poly') if prim else ())]
                for g in kids(prim, 'gr_circle') if prim else ():                       # the ring of a microphone's ground
                    (cx, cy), (ex, ey) = nums(kid(g, 'center')), nums(kid(g, 'end'))
                    r, half = math.hypot(ex - cx, ey - cy), float((kid(g, 'width') or [0, 0])[1]) / 2
                    disc, solid = Point(place(ox + cx, oy + cy)), (kid(g, 'fill') or [0, 'no'])[1] in ('yes', 'solid')
                    extra.append(disc.buffer(r + half) if solid or r <= half else disc.buffer(r + half).difference(disc.buffer(r - half)))
                for g in (k for k in prim or () if type(k) is Node and k[0] in ('gr_line', 'gr_arc', 'gr_rect', 'gr_curve')):    # key contacts
                    half = float((kid(g, 'width') or [0, 0])[1]) / 2
                    if g[0] == 'gr_curve':
                        q = [nums(k) for k in kids(kid(g, 'pts'), 'xy')]
                        line = [[sum(c * v[i] for c, v in zip(((1 - t) ** 3, 3 * t * (1 - t) ** 2, 3 * t * t * (1 - t), t ** 3), q)) for i in (0, 1)]
                                for t in (k / 16 for k in range(17))]
                    else:
                        a0, b0 = (tuple(nums(kid(g, k))) for k in ('start', 'end'))
                        line = (_arc(a0, tuple(nums(kid(g, 'mid'))), b0) if g[0] == 'gr_arc' else
                                [a0, (b0[0], a0[1]), b0, (a0[0], b0[1]), a0] if g[0] == 'gr_rect' else [a0, b0])
                    line = [place(ox + u, oy + v) for u, v in line]
                    if g[0] == 'gr_rect' and (kid(g, 'fill') or [0, 'no'])[1] in ('yes', 'solid'):
                        extra.append(Polygon(line).buffer(half))
                    elif half:
                        extra.append(LineString(line).buffer(half))
                shape = unary_union([shape] + extra)
            of_pin = [(kid(d, k) or ('', ''))[1] for k in ('pintype', 'pinfunction')]
            if any(of_pin):
                self.pin_type[ref, d[1]] = of_pin[0].split('+')[0], of_pin[1]
            names = kid(d, 'layers')[1:]
            lays = tuple(l for l in self.layers if l in names or '*.Cu' in names or ('F&B.Cu' in names and l in ('F.Cu', 'B.Cu')))
            dr = [v for v in (kid(d, 'drill') or ())[1:] if type(v) is str and v != 'oval']
            if not lays and not dr:
                continue
            p = Pad(ref, d[1], self._net(d), px, py, lays, shape, max(map(float, dr)) if dr else 0.0, value,
                    bool(dr) and d[2] != 'np_thru_hole')
            self.pads.append(p)
            self.parts[ref].append(p)

    def _read_zone(self, z):
        ko = kid(z, 'keepout')
        if ko:
            lays = (kid(z, 'layers') or kid(z, 'layer'))[1:]
            lays = [l for l in self.layers if l in lays or '*.Cu' in lays or ('F&B.Cu' in lays and l in ('F.Cu', 'B.Cu'))]
            no = {k[0] for k in ko if type(k) is Node and k[1] == 'not_allowed'}
            for poly in kids(z, 'polygon'):
                g = _polygon([tuple(nums(q)) for q in kids(kid(poly, 'pts'), 'xy')])
                self.keepouts.append((g, lays, 'tracks' in no, 'vias' in no))
            return
        name = kid(z, 'net_name')
        net = name[1] if name else self._net(z)
        for fp in kids(z, 'filled_polygon'):
            lay = kid(fp, 'layer')[1]
            pts = []
            for q in kid(fp, 'pts')[1:]:
                pts += [tuple(nums(q))] if q[0] == 'xy' else _arc(*(tuple(nums(kid(q, k))) for k in ('start', 'mid', 'end')))
            if len(pts) > 2:
                self.fills[lay, net] += _polygons(_polygon(pts))

    def _edges(self, t):
        out = []
        nodes = [(g, None) for k in ('gr_line', 'gr_arc', 'gr_rect', 'gr_poly', 'gr_circle') for g in kids(t, k)]
        for f in kids(t, 'footprint'):
            nodes += [(g, f) for k in ('fp_line', 'fp_arc', 'fp_circle') for g in kids(f, k)]
        for g, f in nodes:
            if (kid(g, 'layer') or ('', ''))[1] != 'Edge.Cuts':
                continue
            what = g[0][3:]
            if what == 'poly':
                pts = [tuple(nums(q)) for q in kids(kid(g, 'pts'), 'xy')]
                pts.append(pts[0])
            elif what == 'circle':
                c, e = nums(kid(g, 'center')), nums(kid(g, 'end'))
                pts = list(Point(c).buffer(math.dist(c, e), 32).exterior.coords)
            else:
                a, b = tuple(nums(kid(g, 'start'))), tuple(nums(kid(g, 'end')))
                pts = (_arc(a, tuple(nums(kid(g, 'mid'))), b) if what == 'arc' and kid(g, 'mid') else
                       list(box(*a, *b).exterior.coords) if what == 'rect' else [a, b])
            if f is not None:
                x, y, *r = map(float, kid(f, 'at')[1:4])
                r = math.radians(r[0]) if r else 0.0
                pts = [(x + u * math.cos(r) + v * math.sin(r), y - u * math.sin(r) + v * math.cos(r)) for u, v in pts]
            out.append(LineString(pts))
        return unary_union(out) if out else LineString()

    # ---- questions
    @functools.cached_property
    def nets(self):
        return sorted(({x.net for x in (*self.pads, *self.tracks, *self.vias)} | {n for _, n in self.fills}) - {''})

    @functools.lru_cache(None)
    def fill(self, layer, net):
        return unary_union([make_valid(p) for p in self.fills.get((layer, net), [])])

    def of(self, net):
        """tracks, vias and pads of a net"""
        return self._by_net.get(net, ([], [], []))

    @functools.cached_property
    def _by_net(self):
        d = collections.defaultdict(lambda: ([], [], []))
        for i, items in enumerate((self.tracks, self.vias, self.pads)):
            for it in items:
                d[it.net][i].append(it)
        return dict(d)

    @functools.cached_property
    def size(self):
        if self.edges.is_empty:
            return MultiPoint([(p.x, p.y) for p in self.pads]).bounds
        return self.edges.bounds

    def height(self, layer, other):
        """dielectric between two copper layers, mm"""
        i, j = sorted((self.layers.index(layer), self.layers.index(other)))
        return sum(self.dielectric[l][0] for l in self.layers[i:j]) + sum(self.copper[l] for l in self.layers[i + 1:j])

    @functools.lru_cache(None)
    def graph(self, net):
        return NetGraph(self, net)

    # ---- writing
    def _net_ref(self, net):
        ids = {v: k for k, v in self._ids.items()}
        return f'(net {ids[net]})' if net in ids else '(net "%s")' % net.replace('\\', '\\\\').replace('"', '\\"')

    def save(self, path, tracks=(), vias=(), remove=()):
        """Write a copy: tracks [(net, layer, width, [points])], vias [(net, x, y, size, drill)], remove [Track or Via].
        Zone fills are not redone: let KiCad refill them (B, or kicad-cli pcb drc --refill-zones --save-board).
        A path that ends in .epcb2 writes an EasyEDA board, for a board that was read from one."""
        text = self.text
        for a, b in sorted((t.span for t in remove), reverse=True):
            text = text[:a] + text[b:]
        new = []
        for net, layer, w, pts in tracks:
            for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
                new.append(f'\t(segment (start {x0:.4f} {y0:.4f}) (end {x1:.4f} {y1:.4f}) (width {w:.4f}) (layer "{layer}") '
                           f'{self._net_ref(net)})')
        for net, x, y, size, drill in vias:
            new.append(f'\t(via (at {x:.4f} {y:.4f}) (size {size}) (drill {drill}) (layers "F.Cu" "B.Cu") {self._net_ref(net)})')
        end = text.rstrip().rfind(')')
        text = text[:end] + '\n'.join(new) + '\n)\n'
        if easyeda.is_easyeda(path):
            return easyeda.write_back(self.path, text, path)
        with open(path, 'w', encoding='utf-8') as f:
            f.write(text)


class NetGraph:
    """The tracks, vias and pads of one net as a graph, for routed lengths.  Zone fills are not followed."""

    def __init__(self, board, net):
        tracks, vias, pads = board.of(net)
        self.pads = pads
        self.adj = collections.defaultdict(list)
        self.on = collections.defaultdict(set)                      # layer -> points
        for t in tracks:
            self.on[t.layer] |= {self._key(p) for p in (t.line.coords[0], t.line.coords[-1])}
        for v in vias:
            for l in v.layers:
                self.on[l].add(self._key((v.x, v.y)))
        for p in pads:
            for l in p.layers:
                for t in tracks:
                    if t.layer == l and t.line.distance(p.shape) <= t.width / 2 + 1e-4:
                        inside = [q for q in (t.line.coords[0], t.line.coords[-1]) if p.shape.distance(Point(q)) < 1e-4]
                        if not inside:                              # passes through, or only its side touches
                            q = t.line.interpolate(t.line.project(Point(p.x, p.y)))
                            inside = [(q.x, q.y)]
                        for q in inside:
                            self.on[l].add(self._key(q))
                            self._join(('pad', p.ref, p.num, p.x, p.y), (l, self._key(q)), math.dist(q, (p.x, p.y)))
                for v in vias:
                    if l in v.layers and p.shape.distance(Point(v.x, v.y)) <= v.size / 2:
                        self._join(('pad', p.ref, p.num, p.x, p.y), (l, self._key((v.x, v.y))), math.dist((v.x, v.y), (p.x, p.y)))
        for v in vias:
            q = self._key((v.x, v.y))
            for a, b in zip(v.layers, v.layers[1:]):
                self._join((a, q), (b, q), 0.0)
        for t in tracks:                                            # copper that only overlaps joins at the cost of the way across
            hits = {}
            for q in list(self.on[t.layer]):
                off = t.line.distance(Point(q))
                if off <= t.width / 2 + 1e-3:
                    at = t.line.project(Point(q))
                    p = q
                    if off > 0.02:
                        p = self._key(t.line.interpolate(at).coords[0])
                        self._join((t.layer, q), (t.layer, p), off)
                    hits[p] = at
            chain = sorted(hits, key=hits.get)
            for a, b in zip(chain, chain[1:]):
                self._join((t.layer, a), (t.layer, b), hits[b] - hits[a])

    @staticmethod
    def _key(p):
        return round(p[0], 3), round(p[1], 3)

    def _join(self, a, b, d):
        self.adj[a].append((b, d))
        self.adj[b].append((a, d))

    def nodes(self, ref, num=None):
        return [n for n in list(self.adj) if n[0] == 'pad' and n[1] == ref and num in (None, n[2])]

    def dist(self, sources):
        """{node: routed length} from the nearest of the sources"""
        import heapq
        best = {s: 0.0 for s in sources}
        heap = [(0.0, i, s) for i, s in enumerate(sources)]
        n = len(heap)
        while heap:
            d, _, a = heapq.heappop(heap)
            if d > best[a]:
                continue
            for b, w in self.adj[a]:
                if d + w < best.get(b, math.inf) - 1e-9:
                    best[b] = d + w
                    n += 1
                    heapq.heappush(heap, (d + w, n, b))
        return best

    def length(self, a, b):
        """shortest routed length between parts (or (ref, pad number)) a and b, inf if tracks alone do not join them"""
        a, b = (x if isinstance(x, tuple) else (x, None) for x in (a, b))
        d = self.dist(self.nodes(*a))
        return min((d[n] for n in self.nodes(*b) if n in d), default=math.inf)
