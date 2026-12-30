"""Routing by negotiation (PathFinder): all nets at once, overlaps allowed at first and dearer each lap.

FastRouter.run() places one net after another and takes others off again where one does not fit; on a very dense board
it stalls, because every single exchange must be an improvement.  Here every net always has a way; nets that lie on
each other look for new ones, and a place many want costs more each lap, until the ones with a choice go elsewhere.
Pads of a plane's net take part: each looks for a place for its via, instead of getting what is left over at the end.

    r = Negotiator(FastRouter(design)); left = r.run()"""
import collections
import math
import random
import time

from shapely.geometry import Point, Polygon
from shapely.prepared import prep

from . import fast_route as fr

PLANE = 3                       # a layer above the routed ones; its cells are only ever goals: "here is a via to the plane"


class Item:
    __slots__ = ('nid', 'name', 'comps', 'goals', 'tracks', 'vias', 'width', 'whole', 'thin')

    def __init__(self, nid, name, comps, goals, width):
        self.nid, self.name, self.comps, self.goals, self.width = nid, name, comps, goals, width
        self.tracks, self.vias, self.whole, self.thin = [], [], False, False


class Negotiator:
    def __init__(self, router, seed=1, via_cost=300, reach=3.0, log=print):
        if fr.NL <= PLANE:
            raise ValueError('set fast_route.NL to 4 before the FastRouter is made')
        self.r, self.via_cost, self.reach, self.log, self.rnd = router, via_cost, reach, log, random.Random(seed)
        self.items = []
        everything = (0, 0, fr.W - 1, fr.H - 1)
        router.lib.router_stamp_stat_box(router.r, PLANE, *everything, fr.WALL, 0)
        for nid, name in enumerate(router.net_names):
            comps = router._net_components(nid)
            if name in fr.PLANES:
                self._taps(nid, name, comps)
            elif len(comps) > 1:
                self.items.append(Item(nid, name, comps, None, fr.route.width(name)))
        self.nets = [i for i in self.items if i.goals is None]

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
        it.whole = self._with(it, lambda: self._lay(it, price, strict, max_iter))
        return it.whole

    def _lay(self, it, price, strict, max_iter):
        r = self.r
        r.lib.router_inside_cost(r.r, max(1, price // 4))
        wide = max(0, math.ceil((it.width - fr.TRACK_W) / (2 * fr.GRID) - 1e-6))

        def way(a, b):
            # first near the straight line, which is quick, then anywhere
            xs, ys = [q[1] for q in a], [q[2] for q in a]
            x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
            t = min(b[::max(1, len(b) // 400)], key=lambda q: max(x0 - q[1], q[1] - x1, 0) + max(y0 - q[2], q[2] - y1, 0))
            m = int(8 / fr.GRID)
            near = min(*xs, t[1]) - m, min(*ys, t[2]) - m, max(*xs, t[1]) + m, max(*ys, t[2]) + m
            for w, extra in ((it.width, wide), (fr.TRACK_W, 0)) if wide and not it.thin else ((min(it.width, fr.TRACK_W) if it.thin else it.width, 0),):
                for window in (near, (0, 0, fr.W, fr.H))[:1 if it.goals is not None and len(it.goals) > 9000 else 2]:
                    r.lib.router_window(r.r, *window)
                    p = r._run_astar(it.nid, a, b, strict=strict, rip_cost=price, via_cost=self.via_cost, max_iter=max_iter, extra_rad=extra)
                    r.lib.router_window(r.r, 0, 0, fr.W, fr.H)
                    if p is not None:
                        r._add_path(it.nid, p, w)
                        return p
                    if extra:                                                   # no room between fine pins; to look again each lap costs most of the time
                        it.thin = True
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
        order = sorted(self.items, key=lambda i: (i.goals is not None, sum(map(len, i.comps))))
        self.walled = [i for i in order if not self.lay(i, price)]
        for i in self.walled:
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
        self.left = left = self.exchange(left, t0)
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
