"""Route a whole board: python -m pcb_fast_route.autoroute board.epcb2 -o routed.epcb2

Reads a .kicad_pcb or an EasyEDA Pro board with its parts placed, connects every net with FastRouter, and writes a
copy with the new tracks and vias.  What is already routed stays, unless --again names the net.

  --skip NET,...      leave these nets open (names or patterns, as in SD_*), for instance those a pour will connect
  --again NET,...     take the tracks and vias of these nets away first
  --width NET=MM      a wider track for a net or pattern; may be given more than once
  --negotiate         all nets at once, overlaps allowed at first and dearer each lap (negotiate.py), instead of one after the
                      other: for dense boards.  Lines that go the same way then run side by side and turn together
  --clearance, --track, --neck, --via, --drill     mm; an EasyEDA board brings its own.  --neck is the width a track may
                      fall back to where --track does not fit

It routes on both outer layers and on the first inner layer that is no plane.  An inner layer filled with a net is a
plane: the net's surface pads get a via to it.  Zone fills are not redone: let KiCad or EasyEDA rebuild them.
Exit code 1 if a net stays open or the new copper comes too near to something."""
import argparse
import collections
import fnmatch
import json
import math
import os
import sys
import types

import shapely
from shapely.affinity import translate
from shapely.geometry import LineString, Point, Polygon, box
from shapely.ops import polygonize
from shapely.strtree import STRtree

from . import easyeda, fast_route, negotiate
from .kicad_board import Board

RULES = {'clearance': 0.15, 'width': 0.2, 'min_width': 0.15, 'via': 0.6, 'drill': 0.3, 'hole_gap': 0.25}
Shim = collections.namedtuple('Shim', 'ref pin net x y w h drill shape layers copper')


def _match(net, patterns):
    return any(fnmatch.fnmatchcase(net, p) for p in patterns)


def board_rules(path):
    """what the board itself says: EasyEDA's default rules, or clearance, hole distance and the default net class of a KiCad project"""
    if easyeda.is_easyeda(path):
        return easyeda.Source(path).rules()
    from .si_pi_fix import project_rules
    out = {k: v for k, v in project_rules(path).items() if k in RULES}
    try:
        with open(os.path.splitext(path)[0] + '.kicad_pro', encoding='utf-8') as f:
            default = next((c for c in json.load(f)['net_settings']['classes'] if c.get('name') == 'Default'), {})
    except (OSError, ValueError, KeyError, TypeError):
        default = {}
    return {**out, **{k: default[q] for k, q in (('width', 'track_width'), ('via', 'via_diameter'), ('drill', 'via_drill')) if default.get(q)}}


def _parts_of(g):
    return [p for p in getattr(g, 'geoms', [g]) if isinstance(p, Polygon) and not p.is_empty]


def _box_in(shape, x, y):
    """(x, y, w, h) of an upright box within the shape: the shape itself if it is one"""
    x0, y0, x1, y1 = shape.bounds
    if shape.area > 0.97 * (x1 - x0) * (y1 - y0):
        return (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0
    c = Point(x, y)
    if not shape.contains(c):
        c = shape.centroid if shape.contains(shape.centroid) else shape.representative_point()
    w = h = 0.0
    for grow_w, grow_h in ((1, 1), (1, 0), (0, 1)):                             # a square first, then longer or higher
        lo, hi = 0.0, max(x1 - x0, y1 - y0)
        for _ in range(12):
            m = (lo + hi) / 2
            a, b = (w + m * grow_w) / 2, (h + m * grow_h) / 2
            lo, hi = (m, hi) if shape.covers(box(c.x - a, c.y - b, c.x + a, c.y + b)) else (lo, m)
        w, h = w + lo * grow_w, h + lo * grow_h
    return c.x, c.y, max(w, 0.02), max(h, 0.02)


class Router(fast_route.FastRouter):
    """FastRouter that also keeps off the exact shape of what is on the board, not only the boxes it knows pads as."""

    def __init__(self, route, copper):
        self.copper = copper                                                    # [(net, layers, shape, is a hole)]
        super().__init__(route)

    def _build_static(self):
        super()._build_static()
        near = fast_route.TRACK_W / 2 + fast_route.CLR
        for net, layers, g in self.copper:
            val = self.NID[net] + 1 if net else fast_route.WALL
            for p in _parts_of(g.buffer(near + 0.005)):
                self._stamp_mask(*fast_route._rasterize_poly(p), layers, val)
            for p in _parts_of(g.buffer(self.via_keep_mm + 0.005)):
                self._stamp_mask(*fast_route._rasterize_poly(p), (0,), val, is_via=True)
        for p in self.pads:                                                     # and into the pads themselves the net may go
            if p.net:
                for l in self.pad_layers[id(p)]:
                    self.lib.router_force_stat_box(self.r, l, fast_route.gx(p.x - p.w / 2), fast_route.gy(p.y - p.h / 2),
                                                   fast_route.gx(p.x + p.w / 2), fast_route.gy(p.y + p.h / 2), self.NID[p.net] + 1)

    def rest_of_planes(self):
        """pads of a plane's net that found no room for a via of their own: a track to the nearest copper that has one"""
        for net, (outer, inner) in fast_route.PLANE_SHAPES.items():
            nid, plane = self.NID[net], Polygon(outer, inner)
            down = {(fast_route.gx(x), fast_route.gy(y)) for x, y in self.routed_vias[nid]}
            down |= {(fast_route.gx(p.x), fast_route.gy(p.y)) for p in self.pads if p.net == net and p.drill > 0
                     and plane.intersects(p.copper or Point(p.x, p.y).buffer(p.w / 2))}
            on, off = [], []
            for c in self._net_components(nid):
                (on if any(q[1:] in down for q in c) else off).append(c)
            on = [q for c in on for q in c]
            for c in sorted(off, key=len) if on else ():
                path = self._run_astar(nid, c, on, strict=1, max_iter=1500000)
                if path is not None:
                    self._add_path(nid, path, fast_route.TRACK_W)
                    on += c


class Job:
    def __init__(self, board, rules=None, skip=(), again=(), widths=()):
        self.b = b = board
        source = easyeda.Source(b.path) if easyeda.is_easyeda(b.path) else None
        if source and source.missing:
            raise ValueError(f'no footprint in the file for {", ".join(source.missing)}: their pads cannot be seen')
        self.rules = r = {**RULES, **board_rules(b.path), **{k: v for k, v in (rules or {}).items() if v}}
        r['min_width'] = min(r['min_width'], r['width'])
        self.skip, self.widths = skip, list(widths)
        self.gone = [t for t in b.tracks + b.vias if t.net and _match(t.net, again)]
        gone = set(map(id, self.gone))
        self.tracks = [t for t in b.tracks if id(t) not in gone]
        self.vias = [v for v in b.vias if id(v) not in gone]
        if source and source.blind or any(len(v.layers) < len(b.layers) for v in self.vias):
            raise ValueError('the board has blind or buried vias; the router knows only vias through the whole board')
        self.dx, self.dy, x1, y1 = b.size
        self.w, self.h = x1 - self.dx, y1 - self.dy
        inner = b.layers[1:-1]
        # an inner layer is a plane of the nets that fill a good part of it
        self.planes, taken = {}, set()
        for l in inner:
            for net in b.nets:
                g = b.fill(l, net)
                if g.area > 0.04 * self.w * self.h:                             # an analog ground fills a corner only
                    taken.add(l)
                    big = max(_parts_of(g), key=lambda p: p.area)
                    if big.area > self.planes.get(net, (None, Polygon()))[1].area:
                        self.planes[net] = l, big
        free = [l for l in inner if l not in taken]
        smd = collections.Counter(p.layers[0] for p in b.pads if len(p.layers) == 1)
        top, back = b.layers[0], b.layers[-1]
        main, other = (top, back) if smd[top] >= smd[back] else (back, top)     # FastRouter fans out fine-pitch parts on its layer 1
        if len(b.layers) < 2:
            raise ValueError('a board with one copper layer: the router needs two')
        self.layer = [other, main] + free[:1]
        self.unused = free[1:]

    def shift(self, g):
        return translate(g, -self.dx, -self.dy)

    def width(self, net):
        return next((w for p, w in reversed(self.widths) if fnmatch.fnmatchcase(net, p)), self.rules['width'])

    def route(self, extra=0.0):
        """the board in the form FastRouter reads"""
        b, r, index = self.b, self.rules, {l: i for i, l in enumerate(self.layer)}
        pads, copper, holes = [], [], []
        for p in b.pads:
            g = self.shift(p.shape)
            on = tuple(index[l] for l in p.layers if l in index)
            if not on and p.layers:
                copper.append((p.net, (), g))
            if p.drill and not p.plated:
                x0, y0, x1, y1 = p.shape.bounds
                if abs((x1 - x0) - (y1 - y0)) < 0.01:
                    holes.append((p.x - self.dx, p.y - self.dy, max(p.drill, x1 - x0)))
                else:
                    copper.append(('', (0, 1, 2), g.buffer(max(0.0, 0.32 - r['clearance']))))
                continue
            if not on:
                continue
            x, y, w, h = _box_in(g, p.x - self.dx, p.y - self.dy)
            through = len(p.layers) > 1
            pads.append(Shim(p.ref, p.num, p.net, x, y, w, h, max(p.drill, 0.01) if through else -1 if on[0] == 1 else 0, 'rect', on, g))
            copper.append((p.net, on if not through else (0, 1, 2), g))
        for v in self.vias:
            x, y = v.x - self.dx, v.y - self.dy
            pads.append(Shim('', '', v.net, x, y, v.size, v.size, v.drill, 'circle', (0, 1, 2), None))
            copper.append((v.net, (0, 1, 2), Point(x, y).buffer(v.size / 2)))
        wires = []
        for t in self.tracks:
            line = self.shift(t.line)
            if t.layer not in index:
                copper.append((t.net, (), line.buffer(t.width / 2)))             # a via must keep off it all the same
            else:
                copper.append((t.net, (index[t.layer],), line.buffer(t.width / 2)))
                if t.net:
                    wires.append((t.net, index[t.layer], list(line.coords), t.width))
        names = [n for n in b.nets if n]
        for p in pads + self.tracks:
            if p.net and p.net not in names:
                names.append(p.net)
        shape = [self.shift(g) for g in polygonize(shapely.set_precision(b.edges, 0.001))]
        keep, layer_keep, via_keep = [], [], []
        for g, layers, no_tracks, no_vias in b.keepouts:
            for q in _parts_of(self.shift(g)):
                if no_tracks:
                    layer_keep += [(('F.Cu', 'B.Cu', 'In1.Cu')[index[l]], tuple(q.exterior.coords)) for l in layers if l in index]
                if no_vias:
                    via_keep += [tuple(c.exterior.coords) for c in _parts_of(q.buffer(r['via'] / 2))]
        whole = [(0, 0), (self.w, 0), (self.w, self.h), (0, self.h)]
        if len(self.layer) < 3:
            layer_keep.append(('In1.Cu', tuple(whole)))
        planes = {n: self.shift(g) for n, (_, g) in self.planes.items()}
        outer = max(shape, key=lambda g: g.area) if shape else Polygon(whole)
        D = types.SimpleNamespace(
            PLANES={n: 1 for n in planes}, PLANE_SHAPES={n: (list(g.exterior.coords), [list(h.coords) for h in g.interiors]) for n, g in planes.items()},
            PREWIRE={'tracks': wires, 'vias': []}, VIA_IN_PAD_OK=set(), BOARD_OUTLINE=list(outer.exterior.coords)[:-1],
            BOARD_CUTOUTS=[list(h.coords) for h in outer.interiors], HOLES=holes, KEEPOUTS=keep, LAYER_KEEPOUTS=layer_keep, VIA_KEEPOUTS=[],
            PAIRS=(), PRE_TAP_REFS=(), OPTIMIZE_DETOURS=True,
            KICAD_RULES={'min_hole_clearance': max(0.2, r['clearance']), 'min_hole_to_hole': r['hole_gap']})
        self.via_keep = via_keep
        wide = {n for n in names if self.width(n) > r['width']}
        return types.SimpleNamespace(
            D=D, BOARD_W=self.w, BOARD_H=self.h, CLR=r["clearance"] + extra, TRACK_W=r['min_width'], VIA_D=r['via'], VIA_DRILL=r['drill'], pads=pads,
            net_names=names, NID={n: i for i, n in enumerate(names)}, POWER_NETS=wide, width=self.width, G=fast_route.GRID), copper

    def run(self, laps=55, groups=None, minutes=None, say=print):
        """groups: None routes net after net; a list of nets that go together ([] for none) routes all at once by negotiation"""
        self.groups, self.minutes, self.say = groups, minutes, say
        return self._twice(laps)

    def _twice(self, laps):
        """routes; self.new_tracks [(net, layer, width, points)], self.new_vias [(net, x, y, size, drill)], self.open [(net, pieces)].
        The router works on a grid and joins pads off it with short pieces, so a gap may come out a little small: then once more with some to spare."""
        self._run(laps, 0.0)
        if self.near():
            first = self.new_tracks, self.new_vias, self.open, len(self.open) + len(self.near())
            self._run(laps, 0.015)
            if len(self.open) + len(self.near()) >= first[3]:
                self.new_tracks, self.new_vias, self.open = first[:3]
        return self

    def _run(self, laps, extra):
        route, copper = self.route(extra)
        for net in route.net_names:                                             # a net to leave open has one pad less to look for
            if _match(net, self.skip):
                route.pads = [p._replace(net='') if p.net == net else p for p in route.pads]
        wires = route.D.PREWIRE                                                 # its tracks stay in `copper`, as something to keep off
        wires['tracks'] = [t for t in wires['tracks'] if not _match(t[0], self.skip)]
        layers, fast_route.NL = fast_route.NL, 3 if self.groups is None else 4   # one more for the negotiation's books
        try:
            fr = Router(route, copper)
            for ko in self.via_keep:
                fr._stamp_mask(*fast_route._rasterize_poly(list(ko)), (0,), fast_route.WALL, is_via=True)
            if self.groups is None:
                fr.run(max_laps=laps)
            else:
                groups = [[n for n in g if not _match(n, self.skip)] for g in self.groups]
                negotiate.Negotiator(fr, groups=[g for g in groups if len(g) > 1], log=self.say).run(laps=laps, minutes=self.minutes)
            fr.rest_of_planes()
        finally:
            fast_route.NL = layers
        r = self.rules
        at = lambda p: (round(p[0] + self.dx, 4), round(p[1] + self.dy, 4))
        name = route.net_names
        self.new_tracks = [(name[n], self.layer[l], w, [at(p) for p in pts]) for n, ts in sorted(fr.routed_tracks.items()) for l, pts, w in ts
                           if l < len(self.layer)]
        vias = [(name[n], *at(v), r['via'], r['drill']) for n, vs in sorted(fr.routed_vias.items()) for v in dict.fromkeys(vs)]
        there, self.new_vias = collections.defaultdict(list), []                # a way that ends in a via of its own net needs no second one there
        for v in self.vias:
            there[v.net].append((v.x, v.y))
        for n, x, y, *size in vias:
            if all(math.dist((x, y), q) > 0.1 for q in there[n]):
                there[n].append((x, y))
                self.new_vias.append((n, x, y, *size))
        fr.lib.router_free(fr.r)
        fr.r = None
        self.open = [(n, k) for n, k in self.pieces().items() if k > 1 and not _match(n, self.skip)]

    def _items(self):
        """(net, layers, copper, new) of all there is"""
        b = self.b
        for p in b.pads:
            if p.plated or not p.drill:
                yield p.net, tuple(p.layers), p.shape, False
        for t in self.tracks:
            yield t.net, (t.layer,), t.line.buffer(t.width / 2), False
        for v in self.vias:
            yield v.net, tuple(b.layers), Point(v.x, v.y).buffer(v.size / 2), False
        for n, l, w, pts in self.new_tracks:
            yield n, (l,), LineString(pts).buffer(w / 2), True
        for n, x, y, size, _ in self.new_vias:
            yield n, tuple(b.layers), Point(x, y).buffer(size / 2), True

    def pieces(self):
        """{net: how many pieces its copper is in}, planes counted, pours on routed layers not"""
        by = collections.defaultdict(list)
        for net, layers, g, _ in self._items():
            if net:
                by[net].append((layers, g))
        for net, (layer, g) in self.planes.items():
            by[net].append(((layer,), g))
        out = {}
        for net, items in by.items():
            root = list(range(len(items)))

            def find(i):
                while root[i] != i:
                    root[i] = i = root[root[i]]
                return i
            for i, j in zip(*STRtree([g for _, g in items]).query([g for _, g in items], 'intersects')):
                if i < j and set(items[i][0]) & set(items[j][0]):
                    root[find(i)] = find(j)
            has_pad = {find(i) for i in range(len(items))}
            out[net] = len(has_pad)
        return out

    def near(self):
        """[(net, what, layer, distance, x, y)] of new copper and holes closer to something else than the rules allow"""
        b, items = self.b, list(self._items())
        need, out = self.rules['clearance'] - 0.002, []
        tree = STRtree([g for _, _, g, _ in items])
        for i, (net, layers, g, new) in enumerate(items):
            if not new:
                continue
            for j in tree.query(g, 'dwithin', need):
                n, ls, h, also = items[j]
                both = set(layers) & set(ls)
                if (n != net or not n) and both and i != j and not (also and j < i):
                    p = shapely.shortest_line(g, h).coords[0]
                    out.append((net, n, sorted(both)[0], round(g.distance(h), 3), round(p[0], 2), round(p[1], 2)))
            if self.b.edges.distance(g) < 0.2:
                p = g.representative_point()
                out.append((net, 'board edge', layers[0], round(self.b.edges.distance(g), 3), round(p.x, 2), round(p.y, 2)))
        holes = [(Point(p.x, p.y).buffer(p.drill / 2) if p.plated else p.shape, p.x, p.y) for p in b.pads if p.drill]
        holes += [(Point(v.x, v.y).buffer(v.drill / 2), v.x, v.y) for v in self.vias]
        new = [(n, Point(x, y).buffer(d / 2), x, y) for n, x, y, _, d in self.new_vias]
        bare = [p.shape for p in b.pads if p.drill and not p.plated]
        for k, (net, g, x, y) in enumerate(new):
            for h, u, v in holes + [q[1:] for q in new[:k]]:
                if g.distance(h) < self.rules['hole_gap'] - 0.005:
                    out.append((net, 'another hole', b.layers[0], round(g.distance(h), 3), round(x, 2), round(y, 2)))
        for net, layers, g, fresh in items:
            for h in bare if fresh else ():
                if g.distance(h) < 0.2:
                    out.append((net, 'an unplated hole', layers[0], round(g.distance(h), 3), round(h.centroid.x, 2), round(h.centroid.y, 2)))
        return out

    def save(self, path):
        return self.b.save(path, tracks=self.new_tracks, vias=self.new_vias, remove=self.gone)


def main(argv=None):
    a = argparse.ArgumentParser(prog='pcb_fast_route.autoroute', description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument('board')
    a.add_argument('-o', '--out', required=True)
    a.add_argument('--skip', default='')
    a.add_argument('--again', default='')
    a.add_argument('--width', action='append', default=[], metavar='NET=MM')
    a.add_argument('--negotiate', action='store_true')
    a.add_argument('--laps', type=int, default=55, help='rounds of rip-up and retry')
    for k in ('clearance', 'track', 'neck', 'via', 'drill'):
        a.add_argument('--' + k, type=float)
    a = a.parse_args(argv)
    names = lambda s: [x for x in s.split(',') if x]
    job = Job(Board(a.board), {'clearance': a.clearance, 'width': a.track, 'min_width': a.neck, 'via': a.via, 'drill': a.drill}, names(a.skip), names(a.again),
              [(n, float(w)) for n, _, w in (x.rpartition('=') for x in a.width)])
    print('mm: ' + ', '.join(f'{k} {job.rules[k]}' for k in RULES))
    print('routing on ' + ', '.join(job.layer) + ''.join(f'; {l} is a plane of {n}' for n, (l, _) in job.planes.items())
          + (f'; not used: {", ".join(job.unused)}' if job.unused else ''))
    groups = None
    if a.negotiate:
        from . import bundle
        from .si_pi import Check
        groups = [g for g in bundle.groups(Check(job.b), bundle.OPTIONS, names(a.skip)) if len(g) > 1]
    job.run(a.laps, groups)
    job.save(a.out)
    near = job.near()
    print(f'{a.out}: {sum(LineString(t[3]).length for t in job.new_tracks):.1f} mm of new track, {len(job.new_vias)} new vias, {len(job.gone)} old pieces taken away')
    for net, k in job.open:
        print(f'! {net} is still in {k} pieces')
    for net, other, layer, d, x, y in near:
        print(f'! {net} is {d} mm from {other or "copper without a net"} on {layer} at {x}, {y}')
    if easyeda.is_easyeda(a.out):
        print('open it in EasyEDA Pro, rebuild the pours and run the DRC there')
    return 1 if job.open or near else 0


if __name__ == '__main__':
    sys.exit(main())
