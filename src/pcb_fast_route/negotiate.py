"""Routing by negotiation (PathFinder): all nets at once, overlaps allowed at first and dearer each lap.

FastRouter.run() places one net after another and takes others off again where one does not fit; on a very dense board
it stalls, because every single exchange must be an improvement.  Here every net always has a way; nets that lie on
each other look for new ones, and a place many want costs more each lap, until the ones with a choice go elsewhere.
Pads of a plane's net take part: each looks for a place for its via, instead of getting what is left over at the end.

groups: lists of nets that start and end near each other (bundle.groups makes them).  A line looks where its mates lie
and pays a little more for each step away from them, so they run side by side and turn together from the first lap on.

    r = Negotiator(FastRouter(design), groups=[['ROW0', 'ROW1']]); left = r.run()"""
import collections
import math
import random
import time

from shapely.geometry import LineString, Point, Polygon
from shapely.ops import unary_union
from shapely.prepared import prep

from . import fast_route as fr

POWER_W = 0.25                  # a wide net that finds no way is tried at this, then at the plain width
PLANE = 3                       # a layer above the routed ones; its cells are only ever goals: "here is a via to the plane"


class Item:
    __slots__ = ('nid', 'name', 'comps', 'goals', 'tracks', 'vias', 'width', 'whole', 'thin')

    def __init__(self, nid, name, comps, goals, width):
        self.nid, self.name, self.comps, self.goals, self.width = nid, name, comps, goals, width
        self.tracks, self.vias, self.whole, self.thin = [], [], False, 0


class Negotiator:
    def __init__(self, router, seed=1, via_cost=300, reach=3.0, log=print, plane_layer=None, groups=(), away=5):
        if fr.NL <= PLANE:
            raise ValueError('set fast_route.NL to 4 before the FastRouter is made')
        self.r, self.via_cost, self.reach, self.log, self.rnd = router, via_cost, reach, log, random.Random(seed)
        self.away = away                                # extra cost of a step (a plain one costs 10) not beside a mate
        self.mates = {n: set(g) - {n} for g in groups for n in g}        # lines meant to run and turn together
        self.exchange_min = 4                           # minutes for the exchange at the end
        self.items, self.plane_layer = [], plane_layer or {}      # {plane net: routed layer its plane is on, or None}
        everything = (0, 0, fr.W - 1, fr.H - 1)
        router.lib.router_stamp_stat_box(router.r, PLANE, *everything, fr.WALL, 0)
        for nid, name in enumerate(router.net_names):
            comps = router._net_components(nid)
            if name in fr.PLANES:
                self._taps(nid, name, comps)
            elif len(comps) > 1:
                self.items.append(Item(nid, name, comps, None, fr.route.width(name)))
        self.nets = [i for i in self.items if i.goals is None]
        self.by_name = {i.name: i for i in self.nets}

    def _taps(self, nid, name, comps):
        outer, holes = fr.PLANE_SHAPES.get(name) or (fr.D.BOARD_OUTLINE, [])
        plane = Polygon(outer, holes).buffer(-0.35, join_style=2)
        inside = prep(plane)
        vias = {(fr.gx(x), fr.gy(y)) for n, x, y in fr.PREWIRE['vias'] if n == name and inside.contains(Point(x, y))}
        vias |= {(fr.gx(p.x), fr.gy(p.y)) for p in self.r.pads if p.net == name and p.drill > 0 and inside.contains(Point(p.x, p.y))}
        for c in comps:
            if any((x, y) in vias for _, x, y in c):
                continue
            _, cx, cy = c[0]
            far = plane.distance(Point(fr.mm(cx), fr.mm(cy))) + self.reach
            n = int(far / fr.GRID)
            step = 1 if far <= self.reach + 0.01 else 4
            goals = [(PLANE, x, y) for x in range(cx - n, cx + n + 1, step) for y in range(cy - n, cy + n + 1, step)
                     if 0 <= x < fr.W and 0 <= y < fr.H and inside.contains(Point(fr.mm(x), fr.mm(y)))]
            self.items.append(Item(nid, name, [c], goals, fr.TRACK_W))

    # one item on the router's books at a time: its own lists, so that the taps of one net stay apart
    def _with(self, it, fn):
        r, n = self.r, it.nid
        keep = r.routed_tracks[n], r.routed_vias[n]
        r.routed_tracks[n], r.routed_vias[n] = it.tracks, it.vias
        try:
            return fn()
        finally:
            it.tracks, it.vias = r.routed_tracks[n], r.routed_vias[n]
            r.routed_tracks[n], r.routed_vias[n] = keep

    def rip(self, it):
        self._with(it, lambda: self.r._stamp_net(it.nid, -1))
        it.tracks, it.vias, it.whole = [], [], False

    def lay(self, it, price, strict=0, max_iter=15000000):
        laid = [self.by_name[m] for m in sorted(self.mates.get(it.name, ())) if m in self.by_name and self.by_name[m].tracks] if it.goals is None else []
        if laid:
            lib, r, rad = self.r.lib, self.r.r, math.ceil((fr.TRACK_W + fr.CLR) / fr.GRID - 1e-6) + 1
            lib.router_bundle(r, 0)
            for m in laid:
                for L, pts, _ in m.tracks:
                    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
                        lib.router_beside_seg(r, L, fr.gx(x0), fr.gy(y0), fr.gx(x1), fr.gy(y1), rad)
            lib.router_bundle(r, self.away)
        it.whole = self._with(it, lambda: self._lay(it, price, strict, max_iter))
        if laid:
            self.r.lib.router_bundle(self.r.r, 0)
        return it.whole

    def _lay(self, it, price, strict, max_iter):
        r = self.r
        r.lib.router_inside_cost(r.r, max(1, price // 4))

        def way(a, b):
            # first near the straight line, which is quick, then anywhere
            xs, ys = [q[1] for q in a], [q[2] for q in a]
            x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
            t = min(b[::max(1, len(b) // 400)], key=lambda q: max(x0 - q[1], q[1] - x1, 0) + max(y0 - q[2], q[2] - y1, 0))
            m = int(8 / fr.GRID)
            near = min(*xs, t[1]) - m, min(*ys, t[2]) - m, max(*xs, t[1]) + m, max(*ys, t[2]) + m
            steps = [w for w in dict.fromkeys((it.width, min(it.width, POWER_W), fr.TRACK_W)) if w <= it.width] if it.goals is None else [it.width, fr.TRACK_W][:1 + (it.width > fr.TRACK_W)]
            for w in steps[min(it.thin, len(steps) - 1):]:
                extra = max(0, math.ceil((w - fr.TRACK_W) / (2 * fr.GRID) - 1e-6))
                for window in (near, (0, 0, fr.W, fr.H))[:1 if it.goals is not None and len(it.goals) > 9000 else 2]:
                    r.lib.router_window(r.r, *window)
                    p = r._run_astar(it.nid, a, b, strict=strict, rip_cost=price, via_cost=self.via_cost, max_iter=max_iter, extra_rad=extra)
                    r.lib.router_window(r.r, 0, 0, fr.W, fr.H)
                    if p is not None:
                        r._add_path(it.nid, p, w)
                        return p
                    if extra and w != steps[-1]:                                # no room between fine pins; to look again each lap costs most of the time
                        it.thin += 1
                        break
        if it.goals is not None:
            return way(it.comps[0], it.goals) is not None
        comps, ok = [list(c) for c in it.comps], True
        while len(comps) > 1:
            comps.sort(key=len)
            a = comps.pop(0)
            of = {q: k for k, c in enumerate(comps) for q in c}
            p = way(a, list(of))
            if p is None:
                ok = False                                                      # walled in by fixed copper
                continue
            comps[of[p[-1]]] += a + p
        return ok

    def clash(self, it, inc=0):
        r, v, n = self.r, it.nid + 1, 0
        for L, pts, _ in it.tracks:
            for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
                n += r.lib.router_dearer_seg(r.r, L, fr.gx(x0), fr.gy(y0), fr.gx(x1), fr.gy(y1), v, inc)
        for x, y in it.vias:
            if r.lib.router_check_via_conflict(r.r, fr.gx(x), fr.gy(y), v):
                n += 1
                for L in (0, 1, 2) if inc else ():
                    r.lib.router_bump_hist(r.r, L, fr.gx(x), fr.gy(y), 2, inc)
        return n

    def run(self, laps=80, price=30, growth=1.18, top=3000, inc=12, minutes=None):
        """-> items that still clash or found no way; fewest seen is what stays"""
        t0 = time.time()
        first = {n: min(sorted(m | {n})) for n, m in self.mates.items()}
        order = sorted(self.items, key=lambda i: (i.goals is not None, i.name not in first, first.get(i.name, ''), sum(map(len, i.comps))))
        self.walled = [i for i in order if not i.whole and not self.lay(i, price)]
        for i in self.walled:
            self.rip(i)                                                         # what it did lay would stay in the way, and nobody would see it
            self.log(f'  no way even alone: {i.name} at {fr.mm(i.comps[0][0][1])}, {fr.mm(i.comps[0][0][2])}')
        self.items = [i for i in self.items if i not in self.walled]
        self.log(f'{len(self.nets)} nets and {len(self.items) - len(self.nets)} plane pads laid, {len(self.walled)} walled in: '
                 f'{sorted({i.name for i in self.walled})} ({time.time() - t0:.0f} s)')
        best, bad, p = None, [], float(price)
        for lap in range(1, laps + 1):
            bad = [i for i in self.items if not i.whole or self.clash(i)]
            nets = {i.name for i in bad if i.goals is None}
            if best is None or len(bad) < best[0]:
                best = len(bad), [(i, i.tracks, i.vias, i.whole) for i in self.items]
            self.log(f'lap {lap}: {len(nets)} nets and {len(bad) - len(nets)} plane pads clash, price {p:.0f} ({time.time() - t0:.0f} s)')
            if not bad or (minutes and time.time() - t0 > 60 * minutes):
                break
            for i in bad:
                self.clash(i, inc)
            self.rnd.shuffle(bad)
            p = min(top, p * growth)
            for i in bad:
                if not i.whole or self.clash(i):                                # may be free by now
                    self.rip(i)
                    self.lay(i, int(p))
        if len(bad) > best[0]:
            for i in self.items:
                self.rip(i)
            for i, i.tracks, i.vias, i.whole in best[1]:
                self._with(i, lambda: self.r._stamp_net(i.nid, +1))
        return self.settle(t0)

    def settle(self, t0):
        """Take off as few clashing items as leave the rest clean, then find them strict ways."""
        off = [i for i in self.items if not i.whole]
        for i in off:
            self.rip(i)
        while True:
            hits = [(self.clash(i), len(i.tracks), k) for k, i in enumerate(self.items) if i.tracks or i.vias]
            worst = max(((c, n, k) for c, n, k in hits if c), default=None)
            if worst is None:
                break
            off.append(self.items[worst[2]])
            self.rip(off[-1])
        left = [i for i in off if not self.lay(i, 1000, strict=1)]
        self.log('  before the exchange: ' + ', '.join(f'{i.name}@{fr.mm(i.comps[0][0][1]):.0f},{fr.mm(i.comps[0][0][2]):.0f}' for i in left))
        self.left = left = self.exchange(left, t0, laps=60, minutes=self.exchange_min)
        self.islands(t0)
        left = self.left
        self.log(f'{len(off)} taken off, {len(left)} of them found no free way ({time.time() - t0:.0f} s)')
        for i in self.items:
            self.r.routed_tracks[i.nid] += i.tracks
            self.r.routed_vias[i.nid] += i.vias
        return sorted({i.name for i in self.items + self.walled if not i.whole})

    def exchange(self, left, t0, laps=12, minutes=4):
        """For each item without a way: take off what lies on its cheapest one, lay it, lay the others again; kept if fewer are left."""
        t1 = time.time()
        for lap in range(laps):
            if not left or time.time() - t1 > 60 * minutes:
                break
            self.rnd.shuffle(left)
            for it in list(left):
                if it.whole or it not in left:
                    continue
                self.rip(it)
                self.lay(it, self.rnd.choice((150, 400, 1000, 3000)))
                self.clash(it, 6)
                moved, was = [], [(it, [], [], False)]
                for o in sorted((i for i in self.items if i is not it and (i.tracks or i.vias)), key=lambda i: len(i.tracks)):
                    if self._near(it, o) and (self.clash(o) or self.clash(it)):
                        was.append((o, o.tracks, o.vias, o.whole))
                        self.rip(o)
                        moved.append(o)
                self.rnd.shuffle(moved)
                fail = [o for o in moved if not self.lay(o, 1000, strict=1)]
                bad = [o for o in fail if o not in left] + ([it] if self.clash(it) or not it.whole else [])
                if len(bad) <= 1:
                    left = [o for o in left if o is not it and not o.whole] + bad
                else:
                    for o, *_ in was:
                        self.rip(o)
                    for o, o.tracks, o.vias, o.whole in was:
                        self._with(o, lambda: self.r._stamp_net(o.nid, +1))
            self.log(f'  exchange {lap + 1}: {len(left)} left ({time.time() - t0:.0f} s)')
        return left

    def _fill(self, name, layer, gap=0.13, thin=0.15):
        """what is left of the plane `name` round the vias and the tracks on its layer: its pieces, largest first"""
        outer, holes = fr.PLANE_SHAPES.get(name) or (fr.D.BOARD_OUTLINE, [])
        cut, rv = [], fr.VIA_D / 2 + gap
        for n, x, y in fr.PREWIRE['vias']:
            if n != name:
                cut.append(Point(x, y).buffer(rv))
        cut += [Point(p.x, p.y).buffer(max(p.w, p.h) / 2 + gap) for p in self.r.pads if p.drill > 0 and p.net != name]
        for i in self.items:
            if i.name != name:
                cut += [Point(q).buffer(rv) for q in i.vias]
                cut += [LineString(q).buffer(w / 2 + gap) for L, q, w in i.tracks if L == layer and len(q) > 1]
        cut += [LineString(t[2]).buffer(t[3] / 2 + gap if len(t) > 3 else 0.2) for t in fr.PREWIRE['tracks'] if t[1] == layer and t[0] != name]
        left = Polygon(outer, holes).buffer(-0.3, join_style=2).difference(unary_union(cut)).buffer(-thin / 2).buffer(thin / 2)
        return sorted(getattr(left, 'geoms', [left]), key=lambda g: -g.area)

    def islands(self, t0, laps=8):
        """Vias that end on a piece of the plane which vias and tracks have cut off join nothing: send them to the main piece."""
        self.cut_off = []
        for lap in range(laps if self.plane_layer else 0):
            cut = []
            for name, layer in self.plane_layer.items():
                main = self._fill(name, layer)[0]
                on, inner = prep(main.buffer(0.02)), prep(main.buffer(-0.05))
                for i in self.items:
                    if i.name == name and i.goals is not None and i.whole and not any(on.contains(Point(q)) for q in i.vias):
                        _, cx, cy = i.comps[0][0]
                        n = int(2 * self.reach / fr.GRID)
                        i.goals = [(PLANE, x, y) for x in range(cx - n, cx + n + 1) for y in range(cy - n, cy + n + 1)
                                   if 0 <= x < fr.W and 0 <= y < fr.H and inner.contains(Point(fr.mm(x), fr.mm(y)))]
                        cut.append(i)
            self.log(f'  plane pads on pieces cut off: {len(cut)} ' + ', '.join(f'{fr.mm(i.comps[0][0][1]):.0f},{fr.mm(i.comps[0][0][2]):.0f}' for i in cut) + f' ({time.time() - t0:.0f} s)')
            self.cut_off = cut
            if not cut:
                break
            for i in cut:
                self.rip(i)
            self.left = self.exchange(self.left + [i for i in cut if not i.goals or not self.lay(i, 1000, strict=1)], t0, laps=30, minutes=self.exchange_min / 2)

    @staticmethod
    def _near(a, b, d=0.6):
        if a.nid == b.nid:
            return False
        def lines(i):
            for L, p, _ in i.tracks:
                for q, s in zip(p, p[1:]):
                    yield L, min(q[0], s[0]), min(q[1], s[1]), max(q[0], s[0]), max(q[1], s[1])
            for x, y in i.vias:
                yield None, x, y, x, y
        bs = list(lines(b))
        return any((L is None or M is None or L == M) and x0 - d <= u1 and u0 <= x1 + d and y0 - d <= v1 and v0 <= y1 + d
                   for L, x0, y0, x1, y1 in lines(a) for M, u0, v0, u1, v1 in bs)
