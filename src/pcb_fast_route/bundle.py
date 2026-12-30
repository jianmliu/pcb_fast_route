"""Route lines that go the same way side by side, as a person does, on a finished .kicad_pcb.

  python -m pcb_fast_route.bundle groups board.kicad_pcb                      which lines go the same way, and how much they do so together
  python -m pcb_fast_route.bundle route  board.kicad_pcb -o new.kicad_pcb     route those groups again, each beside its mates

The lines are taken off the board together, groups first, and routed again around everything else; copper close to their pads stays.
The result is written only if every line is whole and all are better by score(): length, vias, and the length that a line runs
alone.  A higher --via-mm gives fewer vias and looser bundles.  Lines that were not routed before are routed as well: on a new board
use it once the supplies and the fast lines lie, while there is room.
Clocks, fast pairs, quiet analog lines and supplies are never grouped: near each other they disturb, or are disturbed.
Refill the zones and run KiCad's rule check on the result:  kicad-cli pcb drc --refill-zones --save-board new.kicad_pcb
"""
import argparse
import collections
import ctypes
import fnmatch
import itertools
import math
import sys

import numpy as np
import shapely
from shapely import STRtree
from shapely.geometry import LineString, Point
from shapely.ops import substring, unary_union

from .fast_route import WALL, _load_lib
from .kicad_board import Board, Track, Via
from .si_pi import Check, _along

G = 0.05                                    # mm per cell
OPTIONS = {
    'width': 0.127, 'clearance': 0.105,      # of the new lines, mm
    'via': 0.5, 'drill': 0.3,
    'hole_clearance': 0.25, 'hole_to_hole': 0.25, 'edge': 0.4,
    'min_mm': 12.0,                         # shorter lines are not worth a group
    'ends_mm': 12.0,                        # both ends of two lines closer than this: they go the same way
    'via_mm': 5.0, 'alone_mm': 0.5,         # what a via, and a millimetre away from all mates, count in score()
    'fanout_mm': 3.0,                       # a line's old copper this near to its own pads stays: the ways out of a chip are tight
    'laps': 24, 'rounds': 6,                # to find a way for all; to better each
    'quiet_mm': 0.4,                        # new lines stay this far from fast, clock and quiet lines where they can
}


# ---- groups
def _ends(pads):
    """the two pads of a line that are farthest apart"""
    return max(itertools.combinations([(p.x, p.y) for p in pads], 2), key=lambda q: math.dist(*q))


def groups(check, opt, skip=()):
    """[[net]]: lines whose two far ends lie near each other's, big groups first; lines that go alone are groups of one"""
    b = check.b
    no = check.gnd | check.power | check.fast | check.clock | check.quiet
    ends = {}
    for n in b.nets:
        pads = b.of(n)[2]
        if n in no or len(pads) < 2 or any(fnmatch.fnmatchcase(n, s) for s in skip) or any(k[1] == n and v for k, v in b.fills.items()):
            continue
        if math.dist(*_ends(pads)) >= opt['min_mm']:
            ends[n] = _ends(pads)

    def far(a, z):
        (p, q), (u, v) = ends[a], ends[z]
        return min(max(math.dist(p, u), math.dist(q, v)), max(math.dist(p, v), math.dist(q, u)))
    out = [[n] for n in ends]                                       # complete linkage: all in a group are near all others
    while len(out) > 1:
        d, i, j = min((max(far(a, z) for a in out[i] for z in out[j]), i, j) for i in range(len(out)) for j in range(i))
        if d > opt['ends_mm']:
            break
        out[j] += out.pop(i)
    return sorted((sorted(g) for g in out), key=lambda g: (-len(g), g))


def alone(tracks, reach):
    """{net: length in mm without a line of another net of these tracks within reach}, reach edge to edge"""
    out = collections.Counter()
    by = collections.defaultdict(list)
    for t in tracks:
        by[t.layer].append(t)
    for ts in by.values():
        tree = STRtree([t.line for t in ts])
        for t in ts:
            for q, step in _along(t.line, 0.25):
                if not any(ts[i].net != t.net and ts[i].line.distance(q) - (ts[i].width + t.width) / 2 <= reach
                           for i in tree.query(q, 'dwithin', reach + 0.5)):
                    out[t.net] += step
    return out


def measure(tracks, vias, opt):
    size = sum(t.line.length for t in tracks)
    return {'mm': size, 'vias': len(vias), 'alone': sum(alone(tracks, 2.1 * opt['clearance']).values())}


def score(m, opt):
    return m['mm'] + opt['via_mm'] * m['vias'] + opt['alone_mm'] * m['alone']


# ---- routing
def fanout(b, net, room, layers):
    """(tracks, vias) of a net that hang together with a pad of it and end within `room` of that pad"""
    tracks, vias, pads = b.of(net)
    ts, vs = {}, {}
    for p in pads:
        near = p.shape.buffer(room)
        have = [(set(p.layers), p.shape)]
        left = [(t, {t.layer}, t.line.buffer(t.width / 2 - 0.01)) for t in tracks if t.layer in layers and near.covers(t.line)]
        left += [(v, set(b.layers), Point(v.x, v.y).buffer(v.size / 2 - 0.01)) for v in vias if near.covers(Point(v.x, v.y))]
        while have:
            lays, g = have.pop()
            hit = [q for q in left if q[1] & lays and q[2].intersects(g)]
            left = [q for q in left if not any(q is h for h in hit)]
            have += [q[1:] for q in hit]
            for k, *_ in hit:
                (ts if isinstance(k, Track) else vs)[k.span] = k
    return list(ts.values()), list(vs.values())


def pieces(pads, tracks, vias, layers, firm=False, memo=None):
    """[[index]] into pads + tracks + vias: what copper joins.  firm: only where an end or a middle of one lies in the other,
    as KiCad wants it, not where edges just touch.  memo: {} kept between calls with the same objects"""
    memo = {} if memo is None else memo
    items = []
    for o in [*pads, *tracks, *vias]:
        if id(o) not in memo:
            if isinstance(o, Track):
                got = {o.layer}, o.line.buffer(o.width / 2 - 0.01), [Point(o.line.coords[0]), Point(o.line.coords[-1])], o.line
            elif isinstance(o, Via):
                got = set(layers), Point(o.x, o.y).buffer(o.size / 2 - 0.01), [Point(o.x, o.y)], Point(o.x, o.y)
            else:
                got = set(o.layers), o.shape, [Point(o.x, o.y)], Point(o.x, o.y)
            memo[id(o)] = got, o                                    # o itself is kept, so that its id stays its own
        items.append(id(o))

    def meet(i, j):
        key = (i, j, firm) if i < j else (j, i, firm)
        if key not in memo:
            (al, ag, ap, am), (bl, bg, bp, bm) = memo[i][0], memo[j][0]
            memo[key] = bool(al & bl) and ag.intersects(bg) and (not firm or am.distance(bm) < 1e-3
                                                                 or any(q.within(bg) for q in ap) or any(q.within(ag) for q in bp))
        return memo[key]
    out = []
    for i, k in enumerate(items):
        hit = [o for o in out if any(meet(items[j], k) for j in o)]
        out = [o for o in out if not any(o is h for h in hit)] + [[i] + [j for o in hit for j in o]]
    return out


def whole(b, net):
    """do its tracks and vias join all pads?"""
    tracks, vias, pads = b.of(net)
    return sum(min(o) < len(pads) for o in pieces(pads, tracks, vias, b.layers)) <= 1


def _bridge(pads, tracks, vias, layers, memo):
    """short tracks where copper joins by its edges only"""
    tracks = list(tracks)
    for _ in range(len(tracks)):
        items = [*pads, *tracks, *vias]
        firm, loose = pieces(pads, tracks, vias, layers, True, memo), pieces(pads, tracks, vias, layers, False, memo)
        if len(firm) == len(loose):
            break
        part = {i: k for k, o in enumerate(firm) for i in o}
        i, j = next((i, j) for o in loose for i, j in itertools.combinations(o, 2) if part[i] != part[j] and len(pieces(
            [], [items[k] for k in (i, j) if isinstance(items[k], Track)], [items[k] for k in (i, j) if not isinstance(items[k], Track)], layers, False, memo)) == 1)
        (la, _, _, ma), (lb, _, _, mb) = memo[id(items[i])][0], memo[id(items[j])][0]
        line = shapely.shortest_line(ma, mb)
        tracks.append(Track(items[i].net, sorted(la & lb)[0], min(t.width for t in tracks), line, None))
    return tracks


def prune(pads, tracks, vias, layers):
    """without what leads nowhere; pads that were joined stay joined"""
    size = lambda: (len(tracks), len(vias), round(sum(t.line.length for t in tracks), 3))
    for _ in range(6):                                              # what goes may leave a loose end behind
        was = size()
        tracks, vias = _prune(pads, tracks, vias, layers)
        if size() == was:
            break
    return tracks, vias


def _prune(pads, tracks, vias, layers):
    memo, fine = {}, []
    joined = lambda ts, vs: sorted(sorted(i for i in o if i < len(pads)) for o in pieces(pads, ts, vs, layers, True, memo) if min(o) < len(pads))
    tracks, vias = _bridge(pads, tracks, vias, layers, memo), list(vias)
    want = joined(tracks, vias)

    def held(q, t):
        return any(k is not t and t.layer in memo[id(k)][0][0] and q.within(memo[id(k)][0][1]) for k in [*pads, *tracks, *vias])

    def shorts(ts):
        for t in list(ts):                                          # a short end may be covered by the line that it leaves
            rest = [k for k in ts if k is not t]
            if t.line.length < 1.0 and joined(rest, vias) == want:
                ts = rest
        return ts
    tracks = shorts(tracks)
    while True:
        i = next((i for i, t in enumerate(tracks) if not any(t is k for k in fine)
                  and not all(held(Point(e), t) for e in (t.line.coords[0], t.line.coords[-1]))), None)
        if i is None:
            break
        t, rest = tracks[i], tracks[:i] + tracks[i + 1:]
        if joined(rest, vias) == want:
            tracks = rest
            continue
        lo, hi = 0.0, t.line.length                                 # something joins it on the way: only the end goes
        cut = lambda a, b: t._replace(line=substring(t.line, a, b))
        for step in (0.4, 0.05):
            while hi - lo > step and joined(rest + [cut(lo + step, hi)], vias) == want:
                lo += step
            while hi - lo > step and joined(rest + [cut(lo, hi - step)], vias) == want:
                hi -= step
        fine.append(cut(lo, hi))
        tracks = rest + [fine[-1]]
        joined(tracks, vias)
    tracks = shorts(tracks)
    for v in list(vias):
        at, rest = Point(v.x, v.y), [k for k in vias if k is not v]
        on = [k for k in tracks if len(pieces([], [k], [v], layers, True, memo)) == 1]
        if len({k.layer for k in on} | {l for p in pads if p.shape.distance(at) < v.size / 2 for l in p.layers}) < 2:
            if joined(tracks, rest) != want:                        # tracks of one layer met on it: join them there without it
                ways = [(k, shapely.shortest_line(k.line, at)) for k in on]
                tracks = tracks + [k._replace(line=w) for k, w in ways if w.length > 1e-3]
            vias = rest if joined(tracks, rest) == want else vias
    return tracks, vias


class Grid:
    """The two outer layers as the kernel's grid, without the copper of `off`."""

    def __init__(self, check, off, opt, width):
        self.b, self.opt, self.w = check.b, opt, width
        b = self.b
        self.lib = _load_lib()
        x0, y0, x1, y1 = b.size
        self.x0, self.y0 = math.floor(x0) - 1, math.floor(y0) - 1
        self.W, self.H = int((x1 - self.x0 + 1) / G) + 1, int((y1 - self.y0 + 1) / G) + 1
        self.layers = [b.layers[0], b.layers[-1]]
        self.val = {n: i + 1 for i, n in enumerate(sorted(off))}
        self.r = self.lib.router_create(self.W, self.H, 2)
        self.buf = (ctypes.c_int32 * 60000)()
        t, v = width / 2 + opt['clearance'], max(opt['via'] / 2 + opt['clearance'], opt['drill'] / 2 + opt['hole_clearance'])
        self.t_t, self.t_v = self._cells(width + opt['clearance']), self._cells(width / 2 + v)
        self.v_v = self._cells(max(opt['via'] + opt['clearance'], opt['drill'] + opt['hole_to_hole']))
        self._outside(width)
        hole = opt['drill'] / 2 + opt['hole_to_hole']
        for p in b.pads:
            val = self.val.get(p.net, WALL)
            for i, l in enumerate(self.layers):
                if l in p.layers:
                    self._stat(i, p.shape.buffer(t), val)
            self._stat(None, p.shape.buffer(v), val)
            if p.drill:
                self._stat(None, Point(p.x, p.y).buffer(p.drill / 2 + hole), WALL)
                if not p.plated:
                    for i in (0, 1):
                        self._stat(i, Point(p.x, p.y).buffer(p.drill / 2 + opt['hole_clearance'] + width / 2), WALL)
            else:
                self._stat(None, p.shape.buffer(opt['via'] / 2 + 0.05), WALL)       # solder would run into the hole
        self.kept = {n: fanout(b, n, opt['fanout_mm'], self.layers) for n in off}
        for k in [k for k in b.tracks if k.net not in off] + [k for ts, _ in self.kept.values() for k in ts]:
            val = self.val.get(k.net, WALL)
            for i, l in enumerate(self.layers):
                if l == k.layer:
                    self._stat(i, k.line.buffer(k.width / 2 + t), val)
            self._stat(None, k.line.buffer(k.width / 2 + v), val)
        for k in [k for k in b.vias if k.net not in off] + [k for _, vs in self.kept.values() for k in vs]:
            for i in (0, 1):
                self._stat(i, Point(k.x, k.y).buffer(max(k.size / 2 + t, k.drill / 2 + opt['hole_clearance'] + width / 2)), self.val.get(k.net, WALL))
            self._stat(None, Point(k.x, k.y).buffer(max(k.size / 2 + v, k.drill / 2 + hole)), WALL)
        for g, lays, tracks, vias in b.keepouts:
            for i, l in enumerate(self.layers):
                if tracks and l in lays:
                    self._stat(i, g.buffer(width / 2), WALL)
            if vias:
                self._stat(None, g.buffer(opt['via'] / 2), WALL)
        for p in b.pads:                                            # a line may always be inside its own pad
            if p.net in self.val:
                inner = p.shape.buffer(-width / 2)
                core = inner if not inner.is_empty else Point(p.x, p.y).buffer(G)
                for i, l in enumerate(self.layers):
                    if l in p.layers:
                        for y, a, z in self._runs(core):
                            self.lib.router_force_stat_box(self.r, i, a, y, z, y, self.val[p.net])
        for n, (ts, vs) in self.kept.items():                       # nor its own old copper
            for i, g in [(self.layers.index(k.layer), k.line.buffer(0.75 * G)) for k in ts] + [(i, Point(k.x, k.y).buffer(0.75 * G)) for k in vs for i in (0, 1)]:
                for y, a, z in self._runs(g):
                    self.lib.router_force_stat_box(self.r, i, a, y, z, y, self.val[n])
        self.parts = {n: self._parts(n) for n in off}
        self._costs(check)

    def _parts(self, net):
        """[[cell]] of each piece that the pads and the old copper that stays make"""
        ts, vs = self.kept[net]
        pads = self.b.of(net)[2]
        cells = [[(i, *self.cell(p.x, p.y)) for i, l in enumerate(self.layers) if l in p.layers] for p in pads]
        for k in ts:
            i, m = self.layers.index(k.layer), max(1, math.ceil(k.line.length / G))
            cells.append([(i, *self.cell(q.x, q.y)) for q in (k.line.interpolate(j / m, normalized=True) for j in range(m + 1))])
        cells += [[(i, *self.cell(k.x, k.y)) for i in (0, 1)] for k in vs]
        return [list(dict.fromkeys(c for i in o for c in cells[i])) for o in pieces(pads, ts, vs, self.b.layers)]

    def close(self):
        self.lib.router_free(self.r)

    @staticmethod
    def _cells(d):
        return math.ceil(d / G - 1e-6)

    def cell(self, x, y):
        return round((x - self.x0) / G), round((y - self.y0) / G)

    def at(self, i, j):
        return round(self.x0 + i * G, 4), round(self.y0 + j * G, 4)

    def _runs(self, g):
        """(row, first, last) cells whose middle is in g"""
        for q in getattr(g, 'geoms', [g]):
            if q.is_empty or q.geom_type != 'Polygon':
                continue
            a, c, d, e = q.bounds
            i0, i1 = max(0, math.ceil((a - self.x0) / G)), min(self.W - 1, math.floor((d - self.x0) / G))
            j0, j1 = max(0, math.ceil((c - self.y0) / G)), min(self.H - 1, math.floor((e - self.y0) / G))
            if i1 < i0 or j1 < j0:
                continue
            xs, ys = np.meshgrid(self.x0 + np.arange(i0, i1 + 1) * G, self.y0 + np.arange(j0, j1 + 1) * G)
            shapely.prepare(q)
            m = np.pad(shapely.intersects_xy(q, xs, ys).astype(np.int8), ((0, 0), (1, 1)))
            d = np.diff(m, axis=1)
            for (j, a), (_, z) in zip(np.argwhere(d == 1), np.argwhere(d == -1)):
                yield int(j + j0), int(a + i0), int(z + i0 - 1)

    def _stat(self, layer, g, val):
        for y, a, z in self._runs(g):
            self.lib.router_stamp_stat_box(self.r, layer or 0, a, y, z, y, val, int(layer is None))

    def _outside(self, width):
        lines = getattr(self.b.edges, 'geoms', [self.b.edges])
        faces = [shapely.Polygon(f.exterior) for f in shapely.polygonize(list(lines)).geoms]
        whole = shapely.box(self.x0 - 1, self.y0 - 1, self.x0 + self.W * G + 1, self.y0 + self.H * G + 1)
        if faces:
            board = max(faces, key=lambda f: f.area)
            for i in (0, 1):
                self._stat(i, whole.difference(board.buffer(-self.opt['edge'] - width / 2)), WALL)
            self._stat(None, whole.difference(board.buffer(-self.opt['edge'] - self.opt['via'] / 2)), WALL)
        rim = unary_union([l.buffer(self.opt['edge'] + self.opt['via'] / 2) for l in lines])      # cutouts, too
        self._stat(None, rim, WALL)
        for i in (0, 1):
            self._stat(i, unary_union([l.buffer(self.opt['edge'] + width / 2) for l in lines]), WALL)

    def _costs(self, check):
        """dearer: beside lines that disturb or are disturbed, and where the plane under the line is not the main ground"""
        near = check.fast | check.clock | check.quiet
        for i, l in enumerate(self.layers):
            lines = [t.line.buffer(self.opt['quiet_mm'] + (t.width + self.w) / 2) for t in self.b.tracks if t.layer == l and t.net in near - set(self.val)]
            under = self.b.layers[1 if i == 0 else -2]
            planes = {n: self.b.fill(under, n) for n in check.gnd | check.power if self.b.fills.get((under, n))}
            bad = lines
            if planes and under not in self.layers:
                main = max(planes, key=lambda n: planes[n].area)
                full = shapely.Polygon(max(self.b.fills[under, main], key=lambda p: p.area).exterior)
                other = [g for n, g in planes.items() if n != main] + [full.difference(planes[main].buffer(0.3).buffer(-0.3))]
                bad = lines + [g for g in other if not g.is_empty]
            for y, a, z in self._runs(unary_union(bad)) if bad else ():
                self.lib.router_cost_run(self.r, i, y, a, z, 25)
            for p in self.b.pads:                                   # leave the pads of the others a way out
                if p.net in self.val:
                    for y, a, z in self._runs(p.shape.buffer(0.6)):
                        self.lib.router_cost_run(self.r, i, y, a, z, 12 if l in p.layers else 4)

    def beside(self, way):
        for k, p, q in way[0]:
            self.lib.router_beside_seg(self.r, k, *p, *q, self.t_t + 1)

    def clashes(self, net, way):
        return any(self.lib.router_check_seg_conflict(self.r, k, *p, *q, self.val[net]) for k, p, q in way[0]) or \
            any(self.lib.router_check_via_conflict(self.r, *v, self.val[net]) for v in way[1])

    def shut_in(self, net):
        """is there no way between its pads even with all groups off the board?  (Old copper may be closer than our clearance.)"""
        self.lib.router_bundle(self.r, 0)
        got = self.route(net, 0)
        if got:
            self._put(net, *got, -1)
        return not got

    # -- one net
    def _path(self, net, a, z, away, rip=0):
        args = []
        for cells in (a, z):
            args += [(ctypes.c_int32 * (3 * len(cells)))(*itertools.chain(*cells)), len(cells)]
        xs, ys = zip(*((c[1], c[2]) for c in a + z))
        for room in (round(10 / G), self.W + self.H):               # near the pads first, it is much faster
            self.lib.router_window(self.r, min(xs) - room, min(ys) - room, max(xs) + room, max(ys) + room)
            n = self.lib.router_astar(self.r, self.val[net], *args, int(not rip), rip, round(self.opt['via_mm'] / G * 10), 6,
                                      2 * self.W * self.H, 0, self.buf, 20000)
            if n:
                break
        return [tuple(self.buf[3 * i:3 * i + 3]) for i in range(n)]

    def route(self, net, away, rip=0):
        """(tracks, vias) that join the pads of a net, or None; they are on the grid afterwards.  rip: may cross others at that price"""
        self.lib.router_bundle(self.r, away)
        parts = list(self.parts[net])
        tracks, vias = [], []
        start = max(range(len(parts)), key=lambda i: sum(math.dist(parts[i][0][1:], q[0][1:]) for q in parts))
        have = parts.pop(start)
        while parts:
            path = self._path(net, have, [c for q in parts for c in q], away, rip)
            if not path:
                return None                                         # nothing of it has been put on the grid yet
            have = have + path
            hit = [q for q in parts if path[-1] in q]
            parts = [q for q in parts if path[-1] not in q]
            have += [c for q in hit for c in q]
            for k, run in itertools.groupby(path, key=lambda c: c[0]):
                pts = [c[1:] for c in run]
                keep = [q for i, q in enumerate(pts) if i in (0, len(pts) - 1)
                        or (pts[i + 1][0] - q[0], pts[i + 1][1] - q[1]) != (q[0] - pts[i - 1][0], q[1] - pts[i - 1][1])]
                tracks += [(k, p, q) for p, q in zip(keep, keep[1:])]
            for p, q in zip(path, path[1:]):
                if p[0] != q[0] and p[1:] not in vias:
                    vias.append(p[1:])
                    have.append((1 - p[0], *p[1:]))
        self._put(net, tracks, vias, 1)
        self.beside((tracks, vias))
        return tracks, vias

    def _put(self, net, tracks, vias, sign):
        for k, p, q in tracks:
            self.lib.router_dyn_seg(self.r, k, *p, *q, self.t_t, self.t_v, self.val[net], sign)
        for v in vias:
            self.lib.router_dyn_via(self.r, *v, self.t_v, self.v_v, self.val[net], sign)

    def group(self, order, away):
        """{net: (tracks, vias)} in cells, one beside the other in this order, off the grid again; None if one finds no way"""
        self.lib.router_bundle(self.r, 0)
        done = {}
        for i, n in enumerate(order):
            got = self.route(n, away if i else 0)
            if got is None:
                break
            done[n] = got
        self.put(done, -1)
        return done if len(done) == len(order) else None

    def put(self, done, sign):
        for n, got in done.items():
            self._put(n, *got, sign)

    def copper(self, done):
        tracks = [Track(n, self.layers[k], self.w, shapely.LineString([self.at(*p), self.at(*q)]), None) for n, (ts, _) in done.items() for k, p, q in ts]
        vias = [Via(n, *self.at(*v), self.opt['via'], self.opt['drill'], tuple(self.b.layers)) for n, (_, vs) in done.items() for v in vs]
        for n in done:
            ts, vs = prune(self.b.of(n)[2], [t for t in tracks if t.net == n] + self.kept[n][0], [v for v in vias if v.net == n] + self.kept[n][1], self.b.layers)
            tracks, vias = [t for t in tracks if t.net != n] + ts, [v for v in vias if v.net != n] + vs
        return tracks, vias


def orders(b, nets):
    """orders to try: from each side, from the middle, and the longest first"""
    mid = {}
    ends = {n: _ends(b.of(n)[2]) for n in nets}
    (ax, ay), (zx, zy) = ends[max(nets, key=lambda n: math.dist(*ends[n]))]
    for n, (p, q) in ends.items():
        x, y = (p[0] + q[0]) / 2 - ax, (p[1] + q[1]) / 2 - ay
        mid[n] = x * (zy - ay) - y * (zx - ax)
    side = sorted(nets, key=mid.get)
    half = len(side) // 2
    out = [side, side[::-1], sorted(side, key=lambda n: abs(side.index(n) - half)),
           sorted(nets, key=lambda n: -math.dist(*ends[n])), sorted(nets, key=lambda n: math.dist(*ends[n]))]
    return [list(o) for o in dict.fromkeys(map(tuple, out))]


def best_way(grid, nets, opt, tries, aways):
    """(measure, {net: (tracks, vias)}) of the best way for a group on the grid as it is; None if there is none for all"""
    best = None
    for order in orders(grid.b, nets)[:tries]:
        for away in aways if len(nets) > 1 else (0,):
            got = grid.group(order, away)
            if got:
                m = measure(*grid.copper(got), opt)
                if best is None or score(m, opt) < score(best[0], opt):
                    best = m, got
    return best


def negotiate(grid, gs, opt, say=print):
    """({net: (tracks, vias)}, [nets still in each other's way]).  All lines at once: they may cross at first, at a price that rises
    where it happens, until each has its own way (PathFinder).  The lines of a group follow each other; groups go first."""
    lib, r, ways, often = grid.lib, grid.r, {}, collections.Counter()
    lib.router_keep_hist(r, 1)
    todo = set(grid.val)
    for lap in range(int(opt['laps'])):
        lib.router_inside_cost(r, min(100, 30 + 10 * lap))
        for g in gs:
            if not todo & set(g):
                continue
            order = orders(grid.b, g)[0][::1 if lap % 2 else -1]
            lib.router_bundle(r, 0)
            for n in g:                                             # where the mates lie that stay
                if n in ways and n not in todo:
                    grid.beside(ways[n])
            follow = any(n in ways and n not in todo for n in g)
            for n in order:
                if n not in todo:
                    continue
                if n in ways:
                    grid.put({n: ways.pop(n)}, -1)
                ways[n] = grid.route(n, max(2, 12 - lap // 2) if follow else 0, min(1500, 200 + 150 * lap))
                follow = True
        lib.router_update_hist(r, 6 + lap // 4)
        todo = {n for n in ways if grid.clashes(n, ways[n])}
        say(f'lap {lap + 1}: {len(todo)} of {len(ways)} lines cross others' + (': ' + ' '.join(sorted(todo)) if len(todo) < 9 else ''))
        if not todo:
            return ways, []
        often.update(todo if lap > opt['laps'] / 2 else ())
    often.update(todo)                                              # never empty here: some lines still cross
    return ways, [n for n, _ in often.most_common(max(1, len(todo) // 3))]


def together(check, gs, opt, say=print):
    """({group: (tracks, vias)}, [[net]] that find no way): all groups taken off the board at once and laid one after the other"""
    grid = Grid(check, {n for g in gs for n in g}, opt, opt['width'])
    try:
        shut = [n for g in gs for n in g if grid.shut_in(n)]
        if shut:
            return {}, [shut]
        ways, clash = negotiate(grid, gs, opt, say)
        if clash:
            return {}, [clash]
        grid.lib.router_keep_hist(grid.r, 0)
        done = {tuple(g): (measure(*grid.copper({n: ways[n] for n in g}), opt), {n: ways[n] for n in g}) for g in gs}
        for _ in range(int(opt['rounds'])):                         # each once more, now that the others lie
            better, before = 0, sum(score(m, opt) for m, _ in done.values())
            for g in sorted(done, key=lambda g: -score(done[g][0], opt)):
                was, way = done[g]
                grid.put(way, -1)
                got = best_way(grid, list(g), opt, 5, (6, 20))
                if got and score(got[0], opt) < score(was, opt) - 0.5:
                    done[g] = got
                    better += 1
                grid.put(done[g][1], 1)
            say(f'{better} of {len(done)} groups better, score {before:.0f} -> {sum(score(m, opt) for m, _ in done.values()):.0f}')
            if not better:
                break
        return {g: grid.copper(way) for g, (_, way) in done.items()}, []
    finally:
        grid.close()


def run(path, out, opt=None, skip=(), only=None, say=print):
    """Route the groups of a board again and write it to out.  Returns (before, after); None and no file if nothing is won."""
    opt = {**OPTIONS, **(opt or {})}
    c = Check(path)
    gs = [list(g) for g in only or groups(c, opt, skip)]
    blind = sorted({v.net for v in c.b.vias if len(v.layers) < len(c.b.layers)} & {n for g in gs for n in g})
    if blind:                                                       # the grid knows vias through the whole board only
        say('left as they are, blind or buried vias: ' + ' '.join(blind))
        gs = [g for g in ([n for n in g if n not in blind] for g in gs) if g]
    unrouted = [n for g in gs for n in g if not whole(c.b, n)]
    while gs:
        new, no_way = together(c, gs, opt, say)
        if not no_way:
            break
        leave = {n for g in no_way for n in g}
        say('left as they are, no way found: ' + ' '.join(sorted(leave)))
        gs = [g for g in ([n for n in g if n not in leave] for g in gs) if g]
    if not gs:
        return None
    of = lambda g: ([t for n in g for t in c.b.of(n)[0]], [v for n in g for v in c.b.of(n)[1]])
    total = [collections.Counter(), collections.Counter()]
    for g in new:
        was, now = measure(*of(g), opt), measure(*new[g], opt)
        if len(g) == 1:                                             # it has no mates to be beside
            was['alone'] = now['alone'] = 0
        total[0].update(was), total[1].update(now)
        if len(g) > 1:
            say(line(was, now) + '  ' + ' '.join(g))
    say(line(*total) + '  all, with those that go alone')
    broken = [n for g, (ts, vs) in new.items() for n in g if sum(min(o) < len(c.b.of(n)[2]) for o in pieces(
        c.b.of(n)[2], [t for t in ts if t.net == n], [v for v in vs if v.net == n], c.b.layers)) > 1]
    if broken:
        raise AssertionError(('not whole', broken))
    if not unrouted and score(total[1], opt) >= score(total[0], opt):
        say('no better than it was, nothing written')
        return None
    c.b.save(out, [(t.net, t.layer, t.width, list(t.line.coords)) for ts, _ in new.values() for t in ts],
             [(v.net, v.x, v.y, v.size, v.drill) for _, vs in new.values() for v in vs], [k for g in new for q in of(g) for k in q])
    return tuple(map(dict, total))


def line(was, now):
    return f"{was['mm']:6.0f} ->{now['mm']:5.0f} mm {was['vias']:3} ->{now['vias']:3} vias {was['alone']:5.0f} ->{now['alone']:5.0f} mm alone"


def main(argv=None):
    a = argparse.ArgumentParser(prog='pcb_fast_route.bundle', description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument('do', choices=('groups', 'route'))
    a.add_argument('board')
    a.add_argument('-o', '--out')
    a.add_argument('--skip', default='', help='nets to leave alone, comma-separated, * allowed')
    a.add_argument('--group', action='append', help='only this group: nets, comma-separated; may be given again')
    for k, v in OPTIONS.items():
        a.add_argument('--' + k.replace('_', '-'), type=float, default=v)
    a = a.parse_args(argv)
    opt = {k: getattr(a, k) for k in OPTIONS}
    skip = [s for s in a.skip.split(',') if s]
    if a.do == 'groups':
        c = Check(a.board)
        for g in (g for g in groups(c, opt, skip) if len(g) > 1):
            m = measure([t for n in g for t in c.b.of(n)[0]], [v for n in g for v in c.b.of(n)[1]], opt)
            print(f"{m['mm']:5.0f} mm {m['vias']:3} vias {m['alone']:5.0f} mm alone  {' '.join(g)}")
        return 0
    if not a.out:
        raise SystemExit('route needs -o')
    run(a.board, a.out, opt, skip, [g.split(',') for g in a.group] if a.group else None)
    return 0


if __name__ == '__main__':
    sys.exit(main())
