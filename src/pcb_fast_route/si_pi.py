"""Signal and power faults that a design rule check does not see, on a routed .kicad_pcb.

  python -m pcb_fast_route.si_pi init  board.kicad_pcb > si_pi.json       a first configuration, to be completed by hand
  python -m pcb_fast_route.si_pi check board.kicad_pcb [si_pi.json]       exit code 1 when something is left

Call gate(board, config) in the script that writes the order files, so that a board that fails gets none.
What each check means and where its limit comes from: skills/pcb-autoroute/references/si-pi-rules.md.
"""
import argparse
import collections
import fnmatch
import functools
import json
import math
import re
import statistics
import sys

from shapely import STRtree
from shapely.geometry import LineString, MultiPoint, Point

from . import cap_owner, core, owner
from .kicad_board import Board
from .pdn import NetSheet, Open, ampacity, via_ampacity

Finding = collections.namedtuple('Finding', 'check key value limit text x y', defaults=(None, None))

LIMITS = {
    # signals
    'pair_skew_mm': 0.5,            # routed length, P against N
    'pair_apart_mm': 5.0,           # length on which P and N run apart
    'pair_max_mm': 100.0,           # routed length of a pair; the interface's own limit wins: "pair_max_mm": {"USB_DP": 50} in the config
    'pair_detour': 1.5,             # and against the straight way from end to end ...
    'pair_detour_mm': 15.0,         # ... when it costs more than this
    'bus_spread_mm': 1.6,           # longest against shortest line of a group
    'void_mm': 1.0,                 # length of a fast line without copper on the next layer
    'return_via_mm': 2.5,           # from a fast line's layer change to a ground via or capacitor
    'clock_factor': 2.5,            # those two for clocks of some MHz, which are slower than a fast line
    'parallel_h': 3.0,              # quiet beside fast: closer than this many heights over the plane ...
    'parallel_mm': 5.0,             # ... for longer than this
    'detour': 2.0,                  # routed length against the straight way ...
    'detour_mm': 25.0,              # ... when it costs more than this
    'plane_cut_mm': 5.0,            # track of one net on a layer that is meant to be a solid plane
    'core_longer': 1.1,             # a fast line against the same one on the board the core came from (core.py) ...
    'core_longer_mm': 2.0,          # ... when it is longer by more than this; more layer changes are never let through
    # supplies
    'max_mohm': 50.0,
    'max_drop_mv': 50.0,            # used instead when the supply's amps are given
    'rise_k': 20.0,                 # track and via heating at those amps, IPC-2221
    'switch_mohm': 20.0,            # a converter's switch node from the inductor to the chip: full current, whatever its name
    'cap_mm': 4.0,                  # chip supply pin to its capacitor, pad edge to pad edge
    'cap_owner_mm': 5.0,            # capacitor to the chip it belongs to (cap_owner.py), pad edge to pad edge
    **{f'owner_{k}_mm': v for k, v in owner.LIMITS.items()},        # the other small parts to theirs (owner.py), by role
    'cap_ground_mm': 2.0,           # capacitor's ground pad to a ground via
    'thermal_vias': 2,
    'thermal_mm': 0.0,              # how far outside the exposed pad they may stand
    'esd_ground_mm': 1.5,
}
GROUND = cap_owner.GROUND
POWER = re.compile(r'^/?(?!.*(SENSE|_FB|_EN|PGOOD))(\+|VCC|VDD|VBAT|VBUS|VSYS|VIN|VOUT|SYS$|V\d|\d+V\d*|[AD]\d?V(DD|CC|\d))', re.I)
FAST = re.compile(r'(DQS|DQ\d|DM\d|DMI|SDQ|TX[DPN]?\d|RX[DPN]?\d|DSI|CSI|USB|HDMI|TMDS|LVDS|MDI|SSTX|SSRX|PCIE|TRX|TXRX|(^|[/_])D[PNM+-]$)', re.I)
CLOCK = re.compile(r'(CLK|SCK|SCLK|LRCK|WCLK|SWCLK|(^|_)CK\d?([_PN]|$))', re.I)
SLOW = re.compile(r'(_CC\d|_INT|_EN$|_RST|DETECT|_DET$|VBUS|_ID$|_HPD|_CEC|_SDA|_SCL)', re.I)
QUIET = re.compile(r'(MIC|AIN|(^|_)FB\d?$|SENSE|VREF|XTAL|XIN|XOUT|REFCLK_IN)', re.I)
ESD = owner.ESD
ENABLE = re.compile(r'(^|[/_])(EN|ENABLE|PWREN|SHDN)(\d*V?\d*)($|_)', re.I)


def pairs(nets):
    """(P, N) by name: x_P/x_N, x+/x-, xP/xN, x_DP/x_DN"""
    names, out = set(nets), []
    for n in sorted(names):
        for p, m in (('_DP', '_DN'), ('DP', 'DN'), ('_P', '_N'), ('+', '-'), ('P', 'N')):
            if n.endswith(p) and n[:-len(p)] + m in names and len(n) > len(p):
                out.append((n, n[:-len(p)] + m))
                break
        else:
            m = re.match(r'(.*)_P(\d+|_.*)$', n) or re.match(r'(.*)_P(_\w+)$', n)
            if m and f'{m[1]}_N{m[2]}' in names:
                out.append((n, f'{m[1]}_N{m[2]}'))
    return out


def _match(nets, globs):
    return {n for n in nets if any(fnmatch.fnmatchcase(n, g) for g in globs)}


class Check:
    def __init__(self, board, config=None):
        self.b = b = board if isinstance(board, Board) else Board(board)
        self.c = c = dict(config or {})
        self.lim = {**LIMITS, **c.get('limits', {})}
        self.gnd = set(c.get('ground') or [n for n in b.nets if GROUND.search(n)])
        power = _match(b.nets, c['power']) if 'power' in c else {n for n in b.nets if POWER.search(n)}
        self.power = power - self.gnd
        def guess(name, rule):
            return _match(b.nets, c[name]) if name in c else {n for n in b.nets if rule.search(n) and not SLOW.search(n)}
        self.fast = guess('fast', FAST) - self.gnd - self.power
        self.pairs = [tuple(p) for p in c['pairs']] if 'pairs' in c else [p for p in pairs(b.nets) if set(p) <= self.fast]
        self.fast |= {n for p in self.pairs for n in p}
        self.clock = guess('clock', CLOCK) - self.fast - self.gnd - self.power
        self.quiet = guess('quiet', QUIET) - self.fast - self.clock - self.gnd - self.power
        self.skipped, self.table = [], []
        self.owned, self.part_owned, self.groups, self.owner_unknown, self.owner_hints = {}, {}, {}, {}, []

    # ---- signals -------------------------------------------------------------------------------------------------------
    def _parts(self, net):
        return {p.ref for p in self.b.of(net)[2]}

    def pair_skew(self):
        for p, n in self.pairs:
            gp, gn = self.b.graph(p), self.b.graph(n)
            ends = sorted(self._parts(p) & self._parts(n))
            for i, a in enumerate(ends):
                for z in ends[i + 1:]:
                    lp, ln = gp.length(a, z), gn.length(a, z)
                    if math.inf in (lp, ln):
                        continue
                    self.table.append(('pair', f'{p} / {n}', f'{a} - {z}: {lp:.2f} / {ln:.2f} mm'))
                    if abs(lp - ln) > self.lim['pair_skew_mm']:
                        yield Finding('pair_skew', f'{p} {a}-{z}', abs(lp - ln), self.lim['pair_skew_mm'],
                                      f'{p} {lp:.2f} mm, {n} {ln:.2f} mm from {a} to {z}')

    def pair_length(self):
        """a pair that is joined, equal and side by side can still have been sent round the whole board"""
        most = self.c.get('pair_max_mm', {})
        for p, n in self.pairs:
            g = self.b.graph(p)
            ends = sorted(self._parts(p) & self._parts(n))
            for i, a in enumerate(ends):
                for z in ends[i + 1:]:
                    d = g.length(a, z)
                    if d == math.inf:
                        continue
                    way = min(math.dist((u.x, u.y), (v.x, v.y)) for u in self.b.of(p)[2] if u.ref == a for v in self.b.of(p)[2] if v.ref == z)
                    lim = most.get(p, self.lim['pair_max_mm'])
                    if d > lim:
                        yield Finding('pair_length', f'{p} {a}-{z}', d, lim, f'{p}: {d:.0f} mm from {a} to {z}, {lim:.0f} mm allowed')
                    elif p not in most and d > self.lim['pair_detour'] * way and d - way > self.lim['pair_detour_mm']:
                        yield Finding('pair_length', f'{p} {a}-{z}', d, self.lim['pair_detour'] * way,
                                      f'{p}: {d:.0f} mm from {a} to {z} for a way of {way:.0f} mm')

    def pair_apart(self):
        for p, n in self.pairs:
            tp, tn, pads = self.b.of(p)[0], self.b.of(n)[0], self.b.of(p)[2] + self.b.of(n)[2]
            got = []
            for t in tp:
                mates = [u for u in tn if u.layer == t.layer]
                for q, step in _along(t.line, 0.2):
                    if min((q.distance(x.shape) for x in pads), default=9) < 2.0:
                        continue                                # the pads set the distance there
                    got.append((min((u.line.distance(q) - (u.width + t.width) / 2 for u in mates), default=99.0), step, q))
            if not got:
                continue
            gap = _weighted_median([(g, s) for g, s, _ in got])
            far = [(s, q) for g, s, q in got if g > max(2 * gap, gap + 0.2)]
            lone = sum(s for s, _ in far) if gap < 90 else sum(s for _, s, _ in got)
            if lone > self.lim['pair_apart_mm']:
                q = far[len(far) // 2][1] if far else got[0][2]
                yield Finding('pair_apart', p, lone, self.lim['pair_apart_mm'],
                              f'{p} and {n} run apart for {lone:.1f} mm', q.x, q.y)

    def bus_spread(self):
        for bus in self.c.get('buses', ()):
            got = {}
            for n in bus['nets']:
                d = self.b.graph(n).length(bus['from'], bus['to'])
                if d < math.inf:
                    got[n] = d, len(self.b.of(n)[1])
                else:
                    self.skipped.append(f"bus {bus['name']}: {n} has no track from {bus['from']} to {bus['to']}")
            if len(got) < 2:
                continue
            lo, hi = min(got, key=got.get), max(got, key=got.get)
            lim = bus.get('max_spread_mm', self.lim['bus_spread_mm'])
            self.table.append(('bus', bus['name'], f'{got[lo][0]:.2f} to {got[hi][0]:.2f} mm'))
            if got[hi][0] - got[lo][0] > lim:
                yield Finding('bus_spread', bus['name'], got[hi][0] - got[lo][0], lim,
                              f'{lo} {got[lo][0]:.2f} mm, {hi} {got[hi][0]:.2f} mm')
            vias = {v for _, v in got.values()}
            if len(vias) > 1:
                yield Finding('bus_vias', bus['name'], max(vias) - min(vias), 0,
                              'lines with ' + ' and '.join(map(str, sorted(vias))) + ' vias in one group')

    def _limits(self, net):
        k = 1 if net in self.fast else self.lim['clock_factor']
        return self.lim['void_mm'] * k, self.lim['return_via_mm'] * k

    def _planes(self, layer):
        i = self.b.layers.index(layer)
        return [self.b.layers[j] for j in (i - 1, i + 1) if 0 <= j < len(self.b.layers)]

    def _reference(self, layer, q):
        """(net, layer) of the nearest plane over or under a point"""
        best = None
        for l in self._planes(layer):
            for n, (g, tree) in self._fills(l).items():
                if len(tree.query(q, 'within')):
                    h = self.b.height(layer, l)
                    if best is None or h < best[0] - 1e-6:
                        best = h, n, l
        return best and best[1:]

    def _fills(self, layer):
        cache = self.__dict__.setdefault('_fill_cache', {})
        if layer not in cache:
            cache[layer] = {n: (self.b.fills[l, n], STRtree(self.b.fills[l, n])) for l, n in list(self.b.fills)
                            if l == layer and n in self.gnd | self.power and self.b.fills[l, n]}
        return cache[layer]

    def ref_void(self):
        if not any(self._fills(l) for l in self.b.layers):
            self.skipped.append('ref_void, plane_change, return_via: no filled ground or supply zone (fill the zones in KiCad first)')
            return
        for n in sorted(self.fast | self.clock):
            void, bridge = self._limits(n)
            tracks, _, pads = self.b.of(n)
            holes, changes, seen = [], [], []
            for t in tracks:
                run, last = [], None
                seen.append([])
                for q, step in _along(t.line, 0.2):
                    ref = self._reference(t.layer, q)
                    if ref:
                        seen[-1].append((t.line.project(q), ref))
                    if ref is None and not any(t.layer in p.layers and p.shape.distance(q) < 0.3 for p in pads):
                        run.append((q, step))
                    else:
                        if run:
                            holes.append((t, run))
                        run = []
                    if ref and last and ref[0] != last[0] and ref[1] == last[1]:
                        changes.append((q, last[0], ref[0]))
                    last = ref or last
                if run:
                    holes.append((t, run))
            changes += _joint_changes(tracks, seen)
            for size, x, y, layer in _join_runs(holes):
                if size > void:
                    yield Finding('ref_void', f'{n} {layer} {x:.1f},{y:.1f}', size, void,
                                  f'{n} on {layer}: {size:.1f} mm without a plane beside it', x, y)
            for q, a, z in changes:
                d = self._bridge(q, a, z)
                if d > bridge:
                    yield Finding('plane_change', f'{n} {q.x:.1f},{q.y:.1f}', d, bridge,
                                  f'{n} crosses from {a} to {z}; nearest capacitor or via between them {_mm(d)}', q.x, q.y)

    def _bridge(self, q, a, z):
        """distance to what carries return current from net a to net z: a via of the net, or a capacitor between two"""
        if a == z:
            return min((q.distance(Point(v.x, v.y)) for v in self.b.of(a)[1]), default=math.inf)
        return min((min(p.shape.distance(q) for p in pads) for ref, pads in self.b.parts.items()
                    if len(pads) == 2 and {p.net for p in pads} == {a, z} and re.match(r'(C|R|FB|L|NT)', ref)), default=math.inf)

    def return_via(self):
        if not any(self._fills(l) for l in self.b.layers):
            return
        for n in sorted(self.fast | self.clock):
            bridge = self._limits(n)[1]
            tracks, vias, _ = self.b.of(n)
            for v in vias:
                q = Point(v.x, v.y)
                at = {t.layer for t in tracks if t.line.distance(q) <= t.width / 2 + 0.05}
                if len(at) < 2:
                    continue
                refs = {}
                for l in at:                                    # look beside the via: its own antipad has no plane
                    for r in (0.6, 1.0):
                        hit = [self._reference(l, Point(v.x + r * math.cos(k * math.pi / 4), v.y + r * math.sin(k * math.pi / 4)))
                               for k in range(8)]
                        hit = [h for h in hit if h]
                        if hit:
                            refs[l] = collections.Counter(hit).most_common(1)[0][0]
                            break
                if len(refs) < 2 or len(set(refs.values())) < 2:
                    continue
                (a, la), (z, lz) = list(refs.values())[:2]
                d = self._bridge(q, a, z)
                if d > bridge:
                    what = f'{a} via' if a == z else f'{a} - {z} capacitor'
                    yield Finding('return_via', f'{n} {v.x:.1f},{v.y:.1f}', d, bridge,
                                  f'{n} changes its reference from {a} on {la} to {z} on {lz}; nearest {what} {_mm(d)}', v.x, v.y)

    def parallel(self):
        fast = [t for n in self.fast | self.clock for t in self.b.of(n)[0]]
        if not fast or not self.quiet:
            return
        tree = STRtree([t.line for t in fast])
        got = collections.defaultdict(list)
        for n in self.quiet:
            for t in self.b.of(n)[0]:
                h = min((self.b.height(t.layer, l) for l in self._planes(t.layer)), default=0.2)
                near = self.lim['parallel_h'] * h
                for i in tree.query(t.line, 'dwithin', near + t.width):
                    u = fast[i]
                    if u.layer == t.layer:
                        part = t.line.intersection(u.line.buffer(near + (t.width + u.width) / 2, cap_style='flat'))
                        if part.length > 0.05:
                            got[n, u.net].append(part)
        for (n, f), parts in sorted(got.items()):
            size = sum(p.length for p in parts)
            if size > self.lim['parallel_mm']:
                c = max(parts, key=lambda p: p.length).centroid
                yield Finding('parallel', f'{n} {f}', size, self.lim['parallel_mm'],
                              f'{n} runs {size:.1f} mm close beside {f}', c.x, c.y)

    # ---- is it one piece, and only with itself -------------------------------------------------------------------------
    def _copper(self):
        """[(net, layers, shape, the part of a pad, what)] of pads, tracks and vias"""
        b = self.b
        return [(p.net, set(p.layers), p.shape, p.ref, f'{p.ref}.{p.num}') for p in b.pads if p.layers and (p.plated or not p.drill)] + \
            [(t.net, {t.layer}, t.line.buffer(t.width / 2), None, 'track') for t in b.tracks] + \
            [(v.net, set(v.layers), Point(v.x, v.y).buffer(v.size / 2), None, 'via') for v in b.vias]

    def open(self):
        """nets whose pads are not all joined by copper, fills counted.  No clash between nets does not mean that each one is whole."""
        by = collections.defaultdict(list)
        for net, layers, g, pad, what in self._copper():
            if net:
                by[net].append((layers, g, what if pad else None))
        for (l, net), fills in self.b.fills.items():
            by[net] += [({l}, g, None) for g in fills]
        self.pieces = {}
        for net, items in sorted(by.items()):
            pads = [i for i, it in enumerate(items) if it[2]]
            if len(pads) < 2:
                continue
            root = list(range(len(items)))

            def find(i):
                while root[i] != i:
                    root[i] = i = root[root[i]]
                return i
            shapes = [g for _, g, _ in items]
            for i, j in zip(*STRtree(shapes).query(shapes, 'dwithin', 1e-4)):
                if i < j and items[i][0] & items[j][0]:
                    root[find(i)] = find(j)
            k = collections.Counter(find(i) for i in pads)
            self.pieces[net] = len(k)
            if len(k) > 1:
                few = min(k, key=k.get)
                names = [items[i][2] for i in pads if find(i) == few]
                c = shapes[next(i for i in pads if find(i) == few)].centroid
                yield Finding('open', net, len(k), 1, f'{net} is in {len(k)} pieces; apart from the rest: {", ".join(names[:3])}', c.x, c.y)

    def short(self):
        """copper of two nets that touches; two pads of one part may (a net tie).  A program that saves the board may then give both one name, and no rule check sees it again."""
        items = self._copper()
        shapes = [it[2] for it in items]
        seen = set()
        for i, j in zip(*STRtree(shapes).query(shapes, 'intersects')):
            a, z = items[i], items[j]
            if i < j and a[0] != z[0] and a[1] & z[1] and not (a[3] and a[3] == z[3]) and (a[0], z[0]) not in seen:
                c = a[2].intersection(z[2])
                if a[3] and z[3] and c.area < 1e-4:                             # pad beside pad: edge to edge is a matter of clearance
                    continue
                seen |= {(a[0], z[0]), (z[0], a[0])}
                c = c.centroid
                yield Finding('short', f'{a[0] or "no net"} {z[0] or "no net"}', 0, 0,
                              f'{a[4]} of {a[0] or "no net"} touches {z[4]} of {z[0] or "no net"}', c.x, c.y)

    def netlist(self):
        """pads whose net is not the one of the list that was meant: "netlist" in the config, {"U1.5": "SDA"}"""
        want = self.c.get('netlist')
        have = {f'{p.ref}.{p.num}': p.net for p in self.b.pads if p.num}
        for k, net in sorted((want or {}).items()):
            if have.get(k) != net:
                yield Finding('netlist', k, 0, 0, f'{k} is on {have.get(k) or "no net"}, meant was {net or "no net"}' if k in have else f'{k} is gone')

    def questions(self):
        """things only a person can answer: [text].  They fail nothing."""
        nets, out = self._netlist, []
        for n, m in sorted(nets.items()):
            if n in self.gnd | self.power or n.startswith('unconnected-'):
                continue
            if len(m) == 1:
                out.append(f'{n} has only {m[0][0]}.{m[0][1]}: meant to be open?')
            elif ENABLE.search(n) and not any(r[0] == 'R' and {p.net for p in self.b.parts[r]} & (self.gnd | self.power) for r, _ in m):
                out.append(f'{n}: no resistor holds this enable line; what does it do while its driver is off or not fitted?')
        if not self.b.stackup_given:
            out.append('the board file says nothing about its layers: heights over the plane are assumed')
        return out

    def detour(self):
        for n in self.b.nets:
            if n in self.gnd | self.power or any(k[1] == n and v for k, v in self.b.fills.items()):
                continue
            tracks, _, pads = self.b.of(n)
            if len(pads) < 2 or not tracks:
                continue
            size, best = sum(t.line.length for t in tracks), _tree([(p.x, p.y) for p in pads])
            if n in self.fast and not any(n in p for p in self.pairs):
                if size > self.lim['pair_detour'] * best and size - best > self.lim['pair_detour_mm']:
                    yield Finding('detour', n, size / max(best, 0.1), self.lim['pair_detour'], f'{n}, a fast line: {size:.0f} mm of track for a way of {best:.0f} mm')
                continue
            if size > self.lim['detour'] * best and size - best > self.lim['detour_mm']:
                yield Finding('detour', n, size / max(best, 0.1), self.lim['detour'], f'{n}: {size:.0f} mm of track for a way of {best:.0f} mm')

    def plane_cut(self):
        for l in self.c.get('solid_layers', ()):
            for n in self.b.nets:
                size = sum(t.line.length for t in self.b.of(n)[0] if t.layer == l)
                if size > self.lim['plane_cut_mm'] and n not in self.gnd:
                    yield Finding('plane_cut', f'{n} {l}', size, self.lim['plane_cut_mm'], f'{size:.1f} mm of {n} cut into the plane on {l}')

    # ---- supplies ------------------------------------------------------------------------------------------------------
    def supply(self):
        sheets = {}
        for s in self.c.get('supplies', ()):
            net, a, z, amps = s['net'], _end(s['from']), _end(s['to']), s.get('amps')
            name = f"{net} {_name(s['from'])}-{_name(s['to'])}"
            try:
                if net not in sheets:
                    sheets[net] = NetSheet(self.b, net)
                way = sheets[net].between(a, z)
            except Open as e:
                yield Finding('supply', name, math.inf, 0, str(e))
                continue
            mohm = way.ohm * 1e3
            self.table.append(('supply', name, f'{mohm:.1f} mOhm' + (f', {mohm * amps:.0f} mV at {amps} A' if amps else '')))
            if amps:
                lim = s.get('max_drop_mv', self.lim['max_drop_mv'])
                if mohm * amps > lim:
                    yield Finding('supply', name, mohm * amps, lim, f'{mohm:.0f} mOhm, {mohm * amps:.0f} mV lost at {amps} A')
                hot = {}
                for t, i in way.track_amps(amps):
                    can = ampacity(t.width, self.b.copper[t.layer], t.layer in (self.b.layers[0], self.b.layers[-1]), self.lim['rise_k'])
                    if i > can and i / can > hot.get(t.layer, (0,))[0]:
                        hot[t.layer] = i / can, i, can, f'{t.width} mm track', t.line.centroid
                for v, i in way.via_amps(amps):
                    can = via_ampacity(v.drill, self.lim['rise_k'])
                    if i > can and i / can > hot.get('via', (0,))[0]:
                        hot['via'] = i / can, i, can, f'{v.drill} mm via', Point(v.x, v.y)
                for k, (_, i, can, what, q) in hot.items():
                    yield Finding('ampacity', f'{name} {k}', i, can, f'{what} carries {i:.2f} A, {can:.2f} A heat it by {self.lim["rise_k"]:.0f} K',
                                  q.x, q.y)
            elif mohm > s.get('max_mohm', self.lim['max_mohm']):
                yield Finding('supply', name, mohm, s.get('max_mohm', self.lim['max_mohm']), f'{mohm:.0f} mOhm')

    def switch_node(self):
        sheets = {}
        for ref, own in self._owners()[0].items():
            if own.role != 'inductor':
                continue
            for n in {p.net for p in self.b.parts[ref]} & {p.net for p in self.b.parts[own.chip]} - self.gnd - self.power:
                try:
                    sheets[n] = sheets.get(n) or NetSheet(self.b, n)
                    mohm = sheets[n].between(ref, own.chip).ohm * 1e3
                except Open:
                    continue                                    # `open` says so
                self.table.append(('switch', f'{n} {ref}-{own.chip}', f'{mohm:.1f} mOhm'))
                if mohm > self.lim['switch_mohm']:
                    p = self.b.parts[ref][0]
                    yield Finding('switch_node', f'{n} {ref}-{own.chip}', mohm, self.lim['switch_mohm'],
                                  f'{n}, the switch node between {ref} and {own.chip}: {mohm:.0f} mOhm, the track is thin or long', p.x, p.y)

    def _caps(self):
        return {r: p for r, p in self.b.parts.items() if re.match(r'C[\d_]|C$', r) and len(p) == 2}

    def _chips(self):
        return {r: p for r, p in self.b.parts.items() if re.match(r'(U|IC|Q)[\d_]', r) and len(p) >= 3 and not r.startswith('Q')}

    def capacitor(self):
        """nearest capacitor of each chip supply pin, its ground, and its ground via"""
        caps = self._caps()
        self.pin_targets = {}
        only = self.c.get('cap_pins')                           # {"U1": ["4", "7"]}: only these pins of that chip
        for ref, pads in sorted(self._chips().items()):
            own = {p.net for p in pads} & self.gnd
            for pin in pads:
                if pin.net not in self.power or (only and ref in only and pin.num not in only[ref]):
                    continue
                to = [(min(q.shape.distance(pin.shape) for q in c if q.net == pin.net), r) for r, c in caps.items()
                      if pin.net in {q.net for q in c} and {q.net for q in c} & self.gnd]
                d, r = min(to, default=(math.inf, None))
                if r:
                    self.pin_targets.setdefault(r, (ref, pin.num))
                if d > self.lim['cap_mm']:
                    yield Finding('cap_far', f'{ref}.{pin.num}', d, self.lim['cap_mm'],
                                  f'{ref} pin {pin.num} ({pin.net}): nearest capacitor {r or ""} {_mm(d)}', pin.x, pin.y)
                    continue
                back = next(q for q in caps[r] if q.net in self.gnd)
                if own and back.net not in own:
                    yield Finding('cap_ground', f'{ref}.{pin.num} {r}', 0, 0,
                                  f'{r} of {ref} pin {pin.num} returns to {back.net}, the chip to {"/".join(sorted(own))}', back.x, back.y)

    def cap_owner(self):
        """a capacitor away from the chip it belongs to, though another one's may stand there and `capacitor` be content"""
        nets = self._netlist
        self.owned, unknown = cap_owner.owners(nets, self.gnd, {r: o for r, o in self._stated().items() if self._is_cap(r)})
        self.owner_unknown.update({c: 'capacitor: several chips on its rail' for c in unknown})
        for c, own in self.owned.items():
            if own.why == 'only chip on the net':               # no word that it is meant for that chip
                continue
            at = set(cap_owner.spots(nets, c, own, self.gnd))
            live = {n for n, m in nets.items() if at & set(m)}
            d = min((q.shape.distance(p.shape) for q in self.b.parts[c] if q.net in live
                     for p in self.b.parts[own.chip] if (p.ref, p.num) in at), default=math.inf)
            if d > self.lim['cap_owner_mm']:
                q = self.b.parts[c][0]
                yield Finding('cap_owner', c, d, self.lim['cap_owner_mm'],
                              f'{c} belongs to {own.chip}{"." + own.pin if own.pin else ""} ({own.why}): {_mm(d)}', q.x, q.y)

    @functools.cached_property
    def _netlist(self):
        nets = collections.defaultdict(dict)
        for p in self.b.pads:
            if p.net:
                nets[p.net][p.ref, p.num] = 1
        return {n: list(m) for n, m in nets.items()}

    def _stated(self):
        said = {**self.b.owner, **self.c.get('cap_owners', {}), **self.c.get('owners', {})}
        return {r: o for r, o in said.items() if o != '?'}      # "?" from flow init: not filled in yet

    def _is_cap(self, ref):
        """one that decouples or filters; between two signal nets it is treated like a series resistor"""
        return bool(cap_owner.CAP.match(ref)) and len({p.net for p in self.b.parts.get(ref, ())} - self.gnd - self.power) < 2

    def _owners(self):
        return owner.owners(
            self._netlist, self.gnd, self.power, {r: o for r, o in self._stated().items() if not self._is_cap(r)},
            {r: p[0].value for r, p in self.b.parts.items()}, self.b.pin_type, self.c.get('switches'))

    def owner(self):
        """the other small parts, light and key drivers, and switches (owner.py)"""
        nets, parts = self._netlist, self.b.parts
        self.part_owned, self.groups, unknown = self._owners()
        self.owner_unknown.update(unknown)

        def finding(r, d, role, text):
            return Finding('owner', r, d, self.lim[f'owner_{role}_mm'], text, parts[r][0].x, parts[r][0].y)
        for r, own in self.part_owned.items():
            at = set(cap_owner.spots(nets, r, own, self.gnd))
            live = {n for n, m in nets.items() if at & set(m)}
            d = min((q.shape.distance(p.shape) for q in parts[r] if q.net in live for p in parts[own.chip] if (p.ref, p.num) in at), default=math.inf)
            if d > self.lim[f'owner_{own.role}_mm']:
                f = finding(r, d, own.role, f'{r} ({own.role}) belongs to {own.chip}{"." + own.pin if own.pin else ""} ({own.why}): {_mm(d)}')
                if owner.weak(own):
                    self.owner_hints.append(f)
                else:
                    yield f
        for r, g in self.groups.items():
            if g.role == 'lights':
                ends = set(g.ends)
                d = MultiPoint([(p.x, p.y) for e in {e for e, _ in ends} for p in parts[e] if (p.ref, p.num) in ends]).convex_hull.distance(
                    MultiPoint([(p.x, p.y) for p in parts[r]]).convex_hull)
                if d > self.lim['owner_lights_mm']:
                    yield finding(r, d, 'lights', f'{r} drives {len({e for e, _ in ends})} lights or keys: {_mm(d)} from them')
            else:
                mid = {e: MultiPoint([(p.x, p.y) for p in parts[e]]).centroid for e in (r, *g.ends[0], *g.ends[1])}
                # a host may well stand aside: what counts is the way from the nearest one
                best = min(mid[h].distance(mid[r]) + mid[r].distance(mid[j]) - mid[h].distance(mid[j]) for h in g.ends[0] for j in g.ends[1])
                if best > self.lim['owner_switch_mm']:
                    yield finding(r, best, 'switch', f'{r} joins {" and ".join(g.ends[0])} to {" and ".join(g.ends[1])}, but is not on the way: '
                                  f'at least {best:.0f} mm longer')

    def cap_via(self):
        done = set()
        for r, c in sorted(self._caps().items()):
            near = {q.net for q in c}
            if not near & self.power or not near & self.gnd or r in done:
                continue
            back = next(q for q in c if q.net in self.gnd)
            if not any(self.b.fills.get((l, back.net)) for l in self.b.layers if l not in back.layers):
                continue                                        # no ground on another layer to go to
            d = min((back.shape.distance(Point(v.x, v.y)) - v.size / 2 for v in self.b.of(back.net)[1]), default=math.inf)
            if d > self.lim['cap_ground_mm'] and not back.drill:
                yield Finding('cap_via', r, d, self.lim['cap_ground_mm'], f'{r}: ground pad {_mm(d)} from the nearest {back.net} via', back.x, back.y)

    def _exposed(self, pads):
        smd = [p for p in pads if len(p.layers) == 1]
        if len(smd) < 5:
            return None
        big = max(smd, key=lambda p: p.shape.area)
        rest = statistics.median(p.shape.area for p in smd)
        # in the middle of the part, not a tab at its side
        xs, ys = [p.x for p in smd], [p.y for p in smd]
        centre = abs(big.x - (min(xs) + max(xs)) / 2) < 0.6 and abs(big.y - (min(ys) + max(ys)) / 2) < 0.6
        return big if big.shape.area > 4 * rest and centre and big.net else None

    def thermal(self):
        for ref, pads in sorted(self._chips().items()):
            big = self._exposed(pads)
            if not big:
                continue
            land = big.shape.buffer(self.lim['thermal_mm'] + 0.01)
            n = sum(land.covers(Point(v.x, v.y)) for v in self.b.of(big.net)[1])
            n += sum(p.drill > 0 and land.covers(Point(p.x, p.y)) for p in pads if p.net == big.net)
            if n < self.lim['thermal_vias']:
                where = 'in' if not self.lim['thermal_mm'] else f"within {self.lim['thermal_mm']} mm of"
                yield Finding('thermal', ref, n, self.lim['thermal_vias'], f'{ref}: {n} vias {where} its exposed pad ({big.net})', big.x, big.y)

    def esd(self):
        only = self.c.get('esd')
        for ref, pads in sorted(self.b.parts.items()):
            if (ref not in only) if only is not None else not ESD.search(pads[0].value):
                continue
            for g in [p for p in pads if p.net in self.gnd and not p.drill]:
                d = min((g.shape.distance(Point(v.x, v.y)) - v.size / 2 for v in self.b.of(g.net)[1]), default=math.inf)
                d = max(d, 0.0)
                if d > self.lim['esd_ground_mm']:
                    yield Finding('esd', f'{ref}.{g.num}', d, self.lim['esd_ground_mm'], f'{ref} pin {g.num}: {_mm(d)} to a {g.net} via', g.x, g.y)

    # ---- against the board that the core came from ----------------------------------------------------------------------
    @functools.cached_property
    def _core(self):
        return core.Core(self.b, self.c) if self.c.get('core') else None

    def core(self):
        """parts and copper that were to stay as on the older board"""
        for key, n, text, x, y in self._core.findings() if self._core else ():
            yield Finding('core', key, n, 0, text, x, y)

    def core_lines(self):
        """every fast pair and line that both boards have: no longer, and no more layer changes, than it was"""
        for ends, mm, vias, same in self._core.compare(self.pairs, self.fast) if self._core else ():
            name = ' / '.join(n for n, *_ in mm)
            size = lambda d: f'{d:.1f}' if d < math.inf else 'not joined'
            self.table.append(('core', name, f'{ends}: ' + ' / '.join(f'{size(a)} -> {size(z)}' for _, a, z in mm) + ' mm, vias '
                               + ' / '.join(f'{a} -> {z}' for _, a, z in vias) + ('' if same else '  (other ends, so not judged against it)')))
            for (n, a, z), (_, va, vz) in zip(mm, vias) if same else ():
                if z > self.lim['core_longer'] * a and z - a > self.lim['core_longer_mm']:
                    yield Finding('core_lines', f'{n} {ends}', z, a, f'{n}: {size(z)} mm from {ends}, was {a:.1f} mm on the older board')
                if vz > va:
                    yield Finding('core_lines', f'{n} vias', vz, va, f'{n}: {vz} vias, had {va} on the older board')

    def _as_before(self, f):
        """does the older board have this finding too, no worse, at the kept part?  Then it is not this board's doing"""
        if f.check in ('core', 'core_lines', 'open', 'short', 'netlist', 'supply', 'switch_node'):
            return False
        mine = self._core
        if not any(re.search(rf'(?<!\w){re.escape(n)}(?!\w)', f.key) for n in {mine.new_ref(r) for r in mine.parts} | set(mine.names.values())):
            return False
        if self._before is None:
            old = Check(mine.old, {k: v for k, v in self.c.items() if k not in ('core', 'accept', 'netlist', 'off')})
            self._before = {(g.check, g.key): g.value for c in self.CHECKS if c not in ('open', 'short', 'supply', 'switch_node') for g in getattr(old, c)()}
        was = self._before.get((f.check, f.key))
        return was is not None and (was == f.value or abs(was - f.value) <= 0.05 * abs(was) + 0.05)
    _before = None

    CHECKS = ('core', 'core_lines', 'open', 'short', 'netlist', 'pair_skew', 'pair_length', 'pair_apart', 'bus_spread', 'ref_void', 'return_via', 'parallel', 'detour', 'plane_cut',
              'supply', 'switch_node', 'capacitor', 'cap_owner', 'owner', 'cap_via', 'thermal', 'esd')

    def run(self, only=None):
        """(findings that count, accepted ones, accept entries that no longer occur)"""
        found = [f for c in self.CHECKS if (c in only if only is not None else c not in self.c.get('off', ())) for f in getattr(self, c)()]
        accept = self.c.get('accept', {})
        left, ok, hit = [], [], set()
        for f in found:
            k = next((a for a in accept if fnmatch.fnmatchcase(f'{f.check} {f.key}', a)), None)
            if k and accept[k].strip():
                ok.append((f, accept[k]))
                hit.add(k)
            elif self._core and self._as_before(f):
                ok.append((f, 'the same on the board the core came from'))
            else:
                left.append(f)
        return left, ok, [] if only is not None else sorted(set(accept) - hit)


# ---- small geometry
def _mm(d):
    return f'{d:.1f} mm away' if d < math.inf else 'none'


def _end(e):
    return e if isinstance(e, str) else [_end(x) for x in e] if isinstance(e, list) and isinstance(e[0], list) else tuple(e)


def _name(e):
    return e if isinstance(e, str) else '+'.join(map(_name, e)) if isinstance(e[0], list) else '.'.join(e)


def _along(line, step):
    n = max(1, round(line.length / step))
    for i in range(n):
        yield line.interpolate((i + 0.5) / n, normalized=True), line.length / n


def _weighted_median(v):
    v = sorted(v)
    half, s = sum(w for _, w in v) / 2, 0.0
    for x, w in v:
        s += w
        if s >= half:
            return x


def _joint_changes(tracks, seen):
    """[(point, net, net)] where the reference changes from one track to the next one that it touches.
    seen: for each track its samples [(distance along it, (net, layer))]; one without any passes its neighbours' on."""
    tree = STRtree([t.line for t in tracks])
    blank, out = {i: i for i, s in enumerate(seen) if not s}, {}

    def root(i):
        while blank[i] != i:
            i = blank[i]
        return i
    touch = []
    for i, t in enumerate(tracks):
        for e in (t.line.coords[0], t.line.coords[-1]):
            q = Point(e)
            for j in map(int, tree.query(q, 'dwithin', max(u.width for u in tracks) / 2 + 1e-3)):
                u = tracks[j]
                if j != i and u.layer == t.layer and u.line.distance(q) <= u.width / 2 + 1e-3:
                    touch.append((q, i, j))
                    if i in blank and j in blank:
                        blank[root(i)] = root(j)
    beside = collections.defaultdict(list)

    def compare(q, a, z):
        if a[0] != z[0] and a[1] == z[1]:
            out.setdefault((round(q.x, 1), round(q.y, 1), *sorted((a[0], z[0]))), (q, a[0], z[0]))
    for q, i, j in touch:
        near = [min(seen[k], key=lambda s, at=tracks[k].line.project(q): abs(s[0] - at))[1] if seen[k] else None for k in (i, j)]
        if all(near):
            compare(q, *near)
        elif any(near):
            beside[root(j if near[0] else i)].append((q, near[0] or near[1]))
    for refs in beside.values():
        for q, ref in refs[1:]:
            compare(q, refs[0][1], ref)
    return list(out.values())


def _join_runs(holes):
    """runs without a plane that touch each other, across the joints of a track, are one"""
    todo, out = [(t.layer, LineString([(q.x, q.y) for q, _ in r] if len(r) > 1 else [(r[0][0].x, r[0][0].y)] * 2), sum(s for _, s in r))
                 for t, r in holes], []
    while todo:
        layer, g, size = todo.pop()
        lines = [g]
        grown = True
        while grown:
            grown = False
            for o in todo[:]:
                if o[0] == layer and min(o[1].distance(k) for k in lines) < 0.35:
                    todo.remove(o)
                    lines.append(o[1])
                    size += o[2]
                    grown = True
        c = lines[0].interpolate(0.5, normalized=True)
        out.append((size, c.x, c.y, layer))
    return out


def _tree(pts):
    """length of the shortest tree over points"""
    left, total = {i: math.dist(pts[0], p) for i, p in enumerate(pts) if i}, 0.0
    while left:
        i = min(left, key=left.get)
        total += left.pop(i)
        for j in left:
            left[j] = min(left[j], math.dist(pts[i], pts[j]))
    return total


# ---- use
def gate(board, config, out=print):
    """Raise SystemExit when the board has findings.  config: path of a json file or a dict."""
    if isinstance(config, str) or hasattr(config, 'read_text'):
        with open(config, encoding='utf-8') as f:
            config = json.load(f)
    c = Check(board, config)
    left, _, stale = c.run()
    for f in left:
        out(f'{f.check} {f.key}: {f.text}')
    for k in stale:
        out(f'accept "{k}": no longer occurs, take it off the list')
    if left or stale:
        raise SystemExit(f'{c.b.path}: {len(left)} findings, {len(stale)} stale exceptions; no order files')


def template(board):
    c = Check(board)
    b = c.b
    parts = collections.defaultdict(set)
    for n in c.power:
        parts[n] = sorted(c._parts(n), key=lambda r: (r[0] in 'CR', r))
    return {'ground': sorted(c.gnd), 'power': sorted(c.power), 'fast': sorted(c.fast), 'clock': sorted(c.clock), 'quiet': sorted(c.quiet), 'pairs': c.pairs,
            'buses': [], 'solid_layers': [l for l in b.layers[1:-1] if any(b.fills.get((l, g)) for g in c.gnd)],
            'supplies': [{'net': n, 'from': p[0], 'to': p[1], 'amps': 0.5} for n, p in sorted(parts.items())
                         if len(p) > 1 and p[1][0] not in 'CR'],
            'limits': {}, 'accept': {}}


def main(argv=None):
    a = argparse.ArgumentParser(prog='pcb_fast_route.si_pi', description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument('do', choices=('init', 'check'))
    a.add_argument('board')
    a.add_argument('config', nargs='?')
    a.add_argument('--only', help='comma-separated: ' + ', '.join(Check.CHECKS))
    a.add_argument('--json', action='store_true')
    a = a.parse_args(argv)
    if a.do == 'init':
        print(json.dumps(template(a.board), indent=1))
        return 0
    config = core.located(json.load(open(a.config, encoding='utf-8')), a.config) if a.config else {}
    c = Check(a.board, config)
    left, ok, stale = c.run(a.only and a.only.split(','))
    if a.json:
        print(json.dumps({'findings': [f._asdict() for f in left], 'stale': stale, 'table': c.table, 'skipped': c.skipped}, indent=1))
        return bool(left or stale)
    for kind, name, text in c.table:
        print(f'  {kind:7} {name:38} {text}')
    for f in left:
        print(f'! {f.check:12} {f.text}' + (f'  at {f.x:.1f}, {f.y:.1f}' if f.x is not None else '') + f'   [{f.check} {f.key}]')
    for f, why in ok:
        print(f'  accepted     {f.text}: {why}')
    for k in stale:
        print(f'! accept       "{k}" no longer occurs, take it off the list')
    for s in c.skipped + ([] if config.get('supplies') else ['supply: no supplies in the configuration']):
        print(f'? not checked  {s}')
    print(f'{len(left)} findings, {len(ok)} accepted, {len(stale)} stale exceptions')
    return int(bool(left or stale))


if __name__ == '__main__':
    sys.exit(main())
