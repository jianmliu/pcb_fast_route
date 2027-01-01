"""Repairs for what si_pi.py finds, written to a new board file.

  python -m pcb_fast_route.si_pi_fix board.kicad_pcb si_pi.json -o fixed.kicad_pcb [--only supply,length,return,ground,thermal]

  supply    a second, wide way beside a track that is too thin, on the outer layers
  length    bumps on the short leg of a pair and the short lines of a bus
  return    a ground via beside a layer change of a fast line
  ground    a via and a short track at the ground pad of a protection part or capacitor
  thermal   vias in an exposed pad (order them plugged, or set limits.thermal_mm to stand beside the pad)

Clearances are the wider of RULES and the .kicad_pro beside the board; config "rules" goes over both.
Parts do not move, and only a line that gets bumps loses its old track.  Afterwards refill the zones and run KiCad's rules:
  kicad-cli pcb drc --refill-zones --save-board --severity-all fixed.kicad_pcb
A capacitor that is too far away needs a new place, not copper: si_pi prints which, and Check.pin_targets feeds fast_place.py.
"""
import argparse
import heapq
import json
import math
import os
import sys

import numpy as np
import shapely
from scipy.ndimage import distance_transform_edt
from shapely.geometry import LineString, Point

from . import easyeda
from .kicad_board import Board
from .si_pi import Check, _end

RULES = {'clearance': 0.13, 'edge': 0.3, 'via': 0.5, 'drill': 0.3, 'hole_gap': 0.25, 'max_width': 1.0, 'min_width': 0.25}



def project_rules(path):
    """clearance, edge and hole distance from the .kicad_pro beside the board, the widest net class counting for all; of an EasyEDA board from the file itself"""
    if easyeda.is_easyeda(path):
        r = easyeda.Source(path).rules()
        return {k: r[k] + 0.005 * (k == 'clearance') for k in ('clearance', 'hole_gap') if k in r}
    try:
        with open(os.path.splitext(path)[0] + '.kicad_pro', encoding='utf-8') as f:
            d = json.load(f)
    except (OSError, ValueError):
        return {}
    r = d.get('board', {}).get('design_settings', {}).get('rules', {})
    gap = max([r.get('min_clearance', 0)] + [c.get('clearance', 0) for c in d.get('net_settings', {}).get('classes', ())])
    out = {'clearance': gap and gap + 0.005, 'edge': r.get('min_copper_edge_clearance', 0), 'hole_gap': r.get('min_hole_to_hole', 0)}
    return {k: v for k, v in out.items() if v}


FAR = Point(1e6, 1e6)                                           # stands for no copper: the distance to nothing is no number


class Fixer:
    def __init__(self, board, config=None):
        self.check = Check(board, config)
        self.b = self.check.b
        project = project_rules(self.b.path)
        self.rules = {**{k: max(v, project.get(k, 0)) for k, v in RULES.items()}, **(config or {}).get('rules', {})}
        self.tracks, self.vias, self.gone, self.log = [], [], [], []
        self._foreign = {}
        self.hold = set(self.check._core.names.values()) if self.check._core else set()     # lines that stay as they are

    # ---- room ----------------------------------------------------------------------------------------------------------
    def foreign(self, net, layer, zones=True):
        """copper on a layer that the net must keep clear of.  Ground pours give way to it and do not count."""
        key = net, layer, zones, len(self.tracks), len(self.vias), len(self.gone)
        if key not in self._foreign:
            b, c = self.b, self.check
            g = [t.line.buffer(t.width / 2) for t in b.tracks if t.net != net and t.layer == layer and t not in self.gone]
            g += [LineString(p).buffer(w / 2) for n, l, w, p in self.tracks if n != net and l == layer]
            g += [Point(v.x, v.y).buffer(v.size / 2) for v in b.vias if v.net != net and layer in v.layers]
            g += [Point(x, y).buffer(s / 2) for n, x, y, s, _ in self.vias if n != net]
            g += [p.shape for p in b.pads if p.net != net and (layer in p.layers or p.drill)]
            if zones:
                outer = layer in (b.layers[0], b.layers[-1])
                g += [p for (l, n), ps in b.fills.items() if l == layer and n != net and n not in c.gnd and outer for p in ps]
            self._foreign[key] = shapely.union_all(g) if g else FAR
        return self._foreign[key]

    def _no_go(self, kind):
        return shapely.union_all([FAR] + [g for g, _, tracks, vias in self.b.keepouts if (vias if kind == 'via' else tracks)])

    def via_room(self, net, x, y, also=()):
        """may a via of the net stand here?  also: vias about to be added"""
        r, q = self.rules, Point(x, y)
        if self.b.edges.distance(q) < r['edge'] + r['via'] / 2 or self._no_go('via').distance(q) < r['via'] / 2:
            return False
        if any(math.dist((x, y), (v.x, v.y)) < (v.drill + r['drill']) / 2 + r['hole_gap'] for v in self.b.vias):
            return False
        if any(math.dist((x, y), v) < r['drill'] + r['hole_gap'] for v in [(v[1], v[2]) for v in self.vias] + list(also)):
            return False
        if any(p.drill and p.shape.distance(q) < r['drill'] / 2 + r['hole_gap'] for p in self.b.pads):
            return False
        return all(self.foreign(net, l).distance(q) >= r['via'] / 2 + r['clearance'] for l in self.b.layers)

    def add_via(self, net, x, y):
        self.vias.append((net, round(x, 4), round(y, 4), self.rules['via'], self.rules['drill']))

    # ---- return vias and thermal vias ----------------------------------------------------------------------------------
    def returns(self):
        c = self.check
        for f in c.return_via():
            net = next((g for g in sorted(c.gnd) if f'nearest {g} via' in f.text), None)
            if net is None:
                self.log.append(f'return: {f.key}: needs a capacitor between two planes, not done')
                continue
            spot = self._spot(net, f.x, f.y, f.limit - 0.05)
            if spot:
                self.add_via(net, *spot)
                self.log.append(f'return: {net} via at {spot[0]:.2f}, {spot[1]:.2f} for {f.key}')
            elif not any(v[0] == net and math.dist(v[1:3], (f.x, f.y)) <= f.limit for v in self.vias):
                self.log.append(f'return: {f.key}: no room for a via within {f.limit} mm')

    def _spot(self, net, x, y, far):
        """nearest place for a via of the net where a plane of it can join"""
        if any(v[0] == net and math.dist(v[1:3], (x, y)) <= far for v in self.vias):
            return None                                         # one new via serves both legs of a pair
        for r in np.arange(0.5, far + 1e-9, 0.1):
            for k in range(int(2 * math.pi * r / 0.15)):
                u, v = x + r * math.cos(k * 0.15 / r), y + r * math.sin(k * 0.15 / r)
                on = sum(self.b.fill(l, net).distance(Point(u, v)) < 0.05 for l in self.b.layers)
                if on >= 2 and self.via_room(net, u, v) and not any(p.shape.distance(Point(u, v)) < self.rules['via'] / 2 for p in self.b.pads):
                    return u, v
        return None

    def grounds(self):
        """a ground via and a short track for the pads that si_pi's esd and cap_via name"""
        c = self.check
        for f in list(c.esd()) + list(c.cap_via()):
            pad = min((p for p in self.b.parts[f.key.split('.')[0]] if p.net in c.gnd), key=lambda p: math.dist((p.x, p.y), (f.x, f.y)))
            layer, spot = pad.layers[0], None
            c4 = pad.shape.minimum_rotated_rectangle.exterior.coords
            w = min(0.4, math.dist(c4[0], c4[1]), math.dist(c4[1], c4[2]))
            near = pad.shape.buffer(self.rules['via'] / 2 + 0.06)
            for d in np.arange(0, f.limit, 0.1):
                ring = near.buffer(d).exterior
                for k in range(int(ring.length / 0.05)):
                    q = ring.interpolate(k * 0.05)
                    if any(self.b.fill(l, pad.net).distance(q) < 0.05 for l in self.b.layers if l != layer) and self.via_room(pad.net, q.x, q.y) \
                            and all(p is pad or p.shape.distance(q) >= self.rules['via'] / 2 for p in self.b.pads if layer in p.layers) \
                            and self.foreign(pad.net, layer).distance(LineString([(pad.x, pad.y), q])) >= w / 2 + self.rules['clearance']:
                        if spot is None or math.dist((q.x, q.y), (pad.x, pad.y)) < math.dist(spot, (pad.x, pad.y)):
                            spot = q.x, q.y
                if spot:
                    break
            if spot:
                self.add_via(pad.net, *spot)
                self.tracks.append((pad.net, layer, round(w, 2), [(pad.x, pad.y), spot]))
            self.log.append(f'ground: {f.key}: ' + (f'via at {spot[0]:.2f}, {spot[1]:.2f}' if spot else 'no room for a via'))

    def thermal(self):
        c = self.check
        out = c.lim['thermal_mm']
        for f in list(c.thermal()):
            big = c._exposed(self.b.parts[f.key])
            r = self.rules
            land = big.shape.buffer(out) if out else big.shape.buffer(-r['via'] / 2 - 0.02)
            if land.is_empty:
                land = Point(big.x, big.y).buffer(0.02)
            x0, y0, x1, y1 = land.bounds
            step, got = 1.0, []
            xs, ys = ([(lo + hi) / 2 + (i - (n - 1) / 2) * (hi - lo) / max(n - 1, 1) for i in range(n)]
                      for lo, hi, n in ((x0, x1, int((x1 - x0) / step) + 1), (y0, y1, int((y1 - y0) / step) + 1)))
            for y in ys:
                for x in xs:
                    q = Point(x, y)
                    if land.covers(q) and (not out or all(p is big or p.shape.distance(q) > r['via'] / 2 for p in self.b.parts[f.key])) \
                            and self.via_room(big.net, x, y, got):
                        got.append((x, y))
            for x, y in got:
                self.add_via(big.net, x, y)
            self.log.append(f'thermal: {f.key}: {len(got)} vias {"beside" if out else "in"} the pad, {f.value} were there')

    # ---- length --------------------------------------------------------------------------------------------------------
    def lengths(self):
        c = self.check
        done = set()
        for f in list(c.pair_skew()):
            name, ends = f.key.split(' ')
            pair = next(p for p in c.pairs if p[0] == name)
            a, z = ends.split('-')
            la, lz = (self.b.graph(n).length(a, z) for n in pair)
            short = pair[0] if la < lz else pair[1]
            if short not in done and not done & set(pair):
                done.add(short)
                self.stretch(short, abs(la - lz), (a, z))
        for bus in c.c.get('buses', ()):
            d = {n: self.b.graph(n).length(bus['from'], bus['to']) for n in bus['nets']}
            d = {n: v for n, v in d.items() if v < math.inf}
            if d and max(d.values()) - min(d.values()) > bus.get('max_spread_mm', c.lim['bus_spread_mm']):
                for n, v in d.items():
                    if max(d.values()) - v > 0.05 and n not in done:
                        self.stretch(n, max(d.values()) - v, (bus['from'], bus['to']))

    def stretch(self, net, extra, ends):
        """45 degree bumps on straight tracks between the ends until the line is `extra` longer"""
        if net in self.hold:
            self.log.append(f'length: {net}: belongs to the core, left as it is')
            return
        way = self._way(net, *ends)
        r, need = self.rules, extra
        for t in sorted(way, key=lambda t: -t.line.length):
            if need < 0.03:
                break
            if len(t.line.coords) != 2:
                continue
            new, got = self._bumps(t, need, r['clearance'])
            if got:
                self.gone.append(t)
                self.tracks.append((net, t.layer, t.width, new))
                need -= got
        self.log.append(f'length: {net}: {extra - need:.2f} of {extra:.2f} mm added' + ('' if need < 0.1 else ', no room for more'))

    def _way(self, net, a, z):
        g = self.b.graph(net)
        da, dz = g.dist(g.nodes(a)), g.dist(g.nodes(z))
        total = min((da[n] for n in g.nodes(z) if n in da), default=math.inf)
        ok = {n for n in da if n in dz and da[n] + dz[n] <= total + 1e-6}
        key = g._key
        return [t for t in self.b.of(net)[0] if t not in self.gone
                and all((t.layer, key(p)) in ok for p in (t.line.coords[0], t.line.coords[-1]))]

    def _held(self, t):
        """[(from, to)] along the track where something of its own net joins it between its ends"""
        tracks, vias, pads = self.b.of(t.net)
        own = [o.line.buffer(o.width / 2) for o in tracks if o is not t and o.layer == t.layer]
        own += [Point(v.x, v.y).buffer(v.size / 2) for v in vias if t.layer in v.layers] + [p.shape for p in pads if t.layer in p.layers]
        own += self.b.fills.get((t.layer, t.net), [])
        out = []
        for g in own:
            on = t.line.intersection(g.buffer(t.width / 2))
            for part in getattr(on, 'geoms', [on]):
                if not part.is_empty:
                    at = [t.line.project(Point(q)) for q in part.coords]
                    if min(at) > 1e-6 and max(at) < t.line.length - 1e-6:       # at an end: the end stays where it is
                        out.append((min(at), max(at)))
        return out

    def _bumps(self, t, need, clear):
        """(points, length added) of a track with as many bumps as it takes, the smallest height that fits"""
        (x0, y0), (x1, y1) = t.line.coords
        size, gain = t.line.length, 2 * (math.sqrt(2) - 1)
        ux, uy = (x1 - x0) / size, (y1 - y0) / size
        flat, end = 3 * t.width, 0.3
        # what this net itself has beside the track counts too: a bump must not touch the next one's line
        wall = shapely.union_all([self.foreign(t.net, t.layer)] + [o.line.buffer(o.width / 2) for o in self.b.of(t.net)[0]
                                 if o is not t and o.layer == t.layer and o.line.distance(t.line) > 0.01])
        shapely.prepare(wall)
        no = self._no_go('track')
        held = self._held(t)
        best = (None, 0.0)
        for h in (0.2, 0.3, 0.4, 0.5, 0.6, 0.8, 1.0, 1.2):
            pitch = 2 * h + 2 * flat
            if size - 2 * end < 2 * h + flat:
                break
            for side in (1, -1):
                pts, got, at = [(x0, y0)], 0.0, end - pitch
                while True:
                    at += pitch
                    k = min(h, (need - got) / gain)
                    while hit := [hi for lo, hi in held if at < hi and at + 2 * h + flat > lo]:
                        at = max(hit)                           # what joins the track there keeps its straight piece
                    if k < 0.02 or at + 2 * h + flat > size - end + 1e-9:
                        break
                    bump = [(at, 0), (at + k, k), (at + k + flat, k), (at + 2 * k + flat, 0)]
                    xy = [(x0 + u * ux - side * v * uy, y0 + u * uy + side * v * ux) for u, v in bump]
                    body = LineString(xy).buffer(t.width / 2)
                    if wall.distance(body) >= clear and self.b.edges.distance(body) >= self.rules['edge'] and not no.intersects(body):
                        pts += xy
                        got += k * gain
                if got > best[1] + 1e-6:
                    best = pts + [(x1, y1)], got
            if best[1] > need - 0.03:
                break
        return best

    # ---- supply --------------------------------------------------------------------------------------------------------
    def supplies(self):
        bad = {f.key for f in self.check.supply() if f.value < math.inf and f.check in ('supply', 'ampacity')}
        from .si_pi import _name
        for s in self.check.c.get('supplies', ()):
            name = f"{s['net']} {_name(s['from'])}-{_name(s['to'])}"
            if any(k == name or k.startswith(name + ' ') for k in bad):
                self.widen(s['net'], s['from'], s['to'], name)

    def widen(self, net, a, z, name=''):
        r, b, g = self.rules, self.b, 0.1
        outer = [b.layers[0], b.layers[-1]] if len(b.layers) > 1 else b.layers
        ends = [self._pads(net, _end(e)) for e in (a, z)]
        # the search stays near the two ends
        box = shapely.union_all([p.shape for e in ends for p in e]).bounds
        m = 12.0
        x0, y0 = max(b.size[0], box[0] - m), max(b.size[1], box[1] - m)
        nx, ny = int((min(b.size[2], box[2] + m) - x0) / g) + 1, int((min(b.size[3], box[3] + m) - y0) / g) + 1
        X, Y = np.meshgrid(x0 + np.arange(nx) * g, y0 + np.arange(ny) * g)
        fast = shapely.union_all([t.line.buffer(t.width / 2 + 0.3) for n in self.check.fast for t in b.of(n)[0]])
        room, viable = {}, np.ones((ny, nx), bool)
        for l in b.layers:
            wall = shapely.union_all([self.foreign(net, l), b.edges.buffer(max(r['edge'] - r['clearance'], 0.01)), self._no_go('track')]
                                     + ([fast] if l in outer else []))
            shapely.prepare(wall)
            free = distance_transform_edt(~shapely.contains_xy(wall, X, Y)) * g - g * 0.75
            if l in outer:
                room[l] = np.minimum(2 * (free - r['clearance']), r['max_width'])
            viable &= free >= r['via'] / 2 + r['clearance']
        for v in b.vias:                                        # hole to hole
            viable &= np.hypot(X - v.x, Y - v.y) >= (v.drill + r['drill']) / 2 + r['hole_gap']
        for _, x, y, _, drill in self.vias:                     # those of the ways laid before this one, too
            viable &= np.hypot(X - x, Y - y) >= (drill + r['drill']) / 2 + r['hole_gap']
        for p in b.pads:                                        # no open via in a solder pad
            if p.net == net and not p.drill:
                i0, j0, i1, j1 = (int(v) for v in ((p.shape.bounds[0] - x0) / g - 5, (p.shape.bounds[1] - y0) / g - 5,
                                                   (p.shape.bounds[2] - x0) / g + 6, (p.shape.bounds[3] - y0) / g + 6))
                sl = np.s_[max(j0, 0):max(j1, 0), max(i0, 0):max(i1, 0)]
                if X[sl].size:
                    viable[sl] &= shapely.distance(shapely.points(X[sl], Y[sl]), p.shape) >= r['via'] / 2 + 0.05
        start, goal = ({(l, j, i) for p in e for l in outer if l in p.layers for j, i in self._inside(p.shape, x0, y0, g, nx, ny)} for e in ends)
        if not start or not goal:
            self.log.append(f'supply: {name}: no pad on an outer layer')
            return
        best, came, heap = {s: 0.0 for s in start}, {}, [(0.0, s) for s in start]
        heapq.heapify(heap)
        end, VIA = None, 3.0                                    # a layer change costs as much as 3 squares
        while heap:
            d, u = heapq.heappop(heap)
            if d > best[u]:
                continue
            if u in goal:
                end = u
                break
            l, j, i = u
            for dj, di in ((0, 1), (1, 0), (0, -1), (-1, 0), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                v = l, j + dj, i + di
                if 0 <= v[1] < ny and 0 <= v[2] < nx:
                    w = room[l][v[1], v[2]]
                    if w < r['min_width'] and v not in goal and not (u in start or v in start):
                        continue
                    n = d + math.hypot(di, dj) * g / max(w, r['min_width'])
                    if n < best.get(v, math.inf):
                        best[v], came[v] = n, u
                        heapq.heappush(heap, (n, v))
            if viable[j, i]:
                for o in outer:
                    v = o, j, i
                    if o != l and d + VIA < best.get(v, math.inf):
                        best[v], came[v] = d + VIA, u
                        heapq.heappush(heap, (d + VIA, v))
        if end is None:
            self.log.append(f'supply: {name}: no way of at least {r["min_width"]} mm')
            return
        path = [end]
        while path[-1] in came:
            path.append(came[path[-1]])
        self._lay(net, path[::-1], room, x0, y0, g, name)

    def _pads(self, net, end):
        if isinstance(end, list):
            return [p for e in end for p in self._pads(net, e)]
        ref, num = end if isinstance(end, tuple) else (end, None)
        return [p for p in self.b.of(net)[2] if p.ref == ref and num in (None, p.num)]

    @staticmethod
    def _inside(shape, x0, y0, g, nx, ny):
        a, b, c, d = shape.bounds
        return [(j, i) for j in range(max(0, int((b - y0) / g)), min(ny, int((d - y0) / g) + 2))
                for i in range(max(0, int((a - x0) / g)), min(nx, int((c - x0) / g) + 2)) if shape.contains(Point(x0 + i * g, y0 + j * g))]

    def _lay(self, net, path, room, x0, y0, g, name):
        r, size, narrow, nvia = self.rules, 0.0, 9.0, 0

        def at(u):
            return round(x0 + u[2] * g, 4), round(y0 + u[1] * g, 4)
        i = 0
        while i < len(path) - 1:
            a, c = path[i], path[i + 1]
            if a[0] != c[0]:                                    # the layer change, and further vias round it
                x, y = at(a)
                got = [(x, y)]
                for rr in (0.6, 0.7, 0.8):
                    for k in range(16):
                        q = x + rr * math.cos(k * math.pi / 8), y + rr * math.sin(k * math.pi / 8)
                        if len(got) < 3 and self.via_room(net, *q, got) and not any(
                                p.shape.distance(Point(q)) < r['via'] / 2 + 0.05 for p in self.b.of(net)[2] if not p.drill):
                            got.append(q)
                for q in got:
                    self.add_via(net, *q)
                    nvia += 1
                    for l in (a[0], c[0]):
                        w = min(r['via'], 2 * (self.foreign(net, l).distance(LineString([(x, y), q])) - r['clearance'])) if q != (x, y) else 0
                        if w >= r['min_width']:
                            self.tracks.append((net, l, round(w, 2), [(x, y), q]))
                i += 1
                continue
            step, j = (c[1] - a[1], c[2] - a[2]), i + 1
            w = self._width(room, a, c, r)
            while j < len(path) - 1 and path[j + 1][0] == a[0] and (path[j + 1][1] - path[j][1], path[j + 1][2] - path[j][2]) == step \
                    and abs(self._width(room, path[j], path[j + 1], r) - w) < 0.15:
                w = min(w, self._width(room, path[j], path[j + 1], r))
                j += 1
            p, q = at(a), at(path[j])
            w = min(w, 2 * (self.foreign(net, a[0]).distance(LineString([p, q])) - r['clearance']))
            w = math.floor(w * 20 + 1e-6) / 20
            if w < 0.1:                                         # inside a crowded pad, whose copper is there already
                i = j
                continue
            self.tracks.append((net, a[0], w, [p, q]))
            size += math.dist(p, q)
            narrow = min(narrow, w)
            i = j
        self.log.append(f'supply: {name}: {size:.0f} mm beside the old way, at least {narrow:.2f} mm wide, {nvia} vias')

    @staticmethod
    def _width(room, a, c, r):
        return max(min(room[a[0]][a[1], a[2]], room[c[0]][c[1], c[2]]), 0.1)

    # ---- all -----------------------------------------------------------------------------------------------------------
    DO = {'supply': supplies, 'length': lengths, 'return': returns, 'ground': grounds, 'thermal': thermal}

    def run(self, only=None):
        for k, f in self.DO.items():
            if not only or k in only:
                f(self)
        return self.log

    def save(self, path):
        self.b.save(path, self.tracks, self.vias, self.gone)


def main(argv=None):
    a = argparse.ArgumentParser(prog='pcb_fast_route.si_pi_fix', description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument('board')
    a.add_argument('config')
    a.add_argument('-o', '--out', required=True)
    a.add_argument('--only', help=', '.join(Fixer.DO))
    a = a.parse_args(argv)
    if os.path.realpath(a.out) == os.path.realpath(a.board):
        sys.exit('the output must be another file than the board')
    with open(a.config, encoding='utf-8') as f:
        config = json.load(f)
    fix = Fixer(Board(a.board), config)
    print('\n'.join(fix.run(a.only and a.only.split(','))) or 'nothing to do')
    fix.save(a.out)
    print(f'{a.out}: {len(fix.tracks)} tracks and {len(fix.vias)} vias added.  Now refill the zones and run the design rule check.')


if __name__ == '__main__':
    main()
