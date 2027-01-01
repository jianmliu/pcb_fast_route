"""Keep the proven part of an older board: its parts and their copper come over as one block and stay, only the rest is routed.

In the config of flow.py and si_pi.py:

  "core": {"board": "older.kicad_pcb",         the board it comes from, KiCad or EasyEDA Pro; a relative path counts from the config
           "parts": ["U1", "C1*", "J2"],       these stand as they did, and the copper between them comes along
           "nets":  ["CSI_*"],                 the whole copper of these nets, and the parts on them
           "at":    [dx, dy, turn],            where the block went, mm and degrees (x' = x + dx at turn 0).  Left out: as most of the parts stand now
           "refs":  {"U1": "U7"}}              parts that have another name on the new board

Copper that led to parts outside the core is cut back to the last joint.  Nets may have new names: each pad says which one.
On a KiCad board the parts are moved to their place and all of it is locked.  EasyEDA parts cannot be moved from here: they must stand right.
"""
import collections
import fnmatch
import functools
import math
import os

from shapely.geometry import LineString, MultiPoint, Point
from shapely.strtree import STRtree

from .kicad_board import Board, kid, kids, parse

NEAR = 0.02                                                     # mm: the same place


@functools.lru_cache(8)
def _read(path, when):
    return Board(path)


def read(path):
    return _read(os.path.realpath(path), os.stat(path).st_mtime_ns)


def located(config, path):
    """the config with the old board's path made whole; it counts from the folder of the config file"""
    if config.get('core', {}).get('board'):
        config = {**config, 'core': {**config['core'], 'board': os.path.join(os.path.dirname(os.path.abspath(path)), config['core']['board'])}}
    return config


def poses(b):
    """{part: (x, y, turn, layer, its place in the file)}"""
    out = {}
    for f in kids(b.tree, 'footprint') + kids(b.tree, 'module'):
        ref = next((p[2] for p in kids(f, 'property') if len(p) > 2 and p[1] == 'Reference'), None) or \
            next((p[2] for p in kids(f, 'fp_text') if p[1] == 'reference'), '?')
        x, y, *r = map(float, kid(f, 'at')[1:4])
        out[ref] = x, y, r[0] if r else 0.0, kid(f, 'layer')[1], f
    return out


def _turned(a):
    return (a + 180) % 360 - 180


def _any(names, globs):
    return {n for n in names if any(fnmatch.fnmatchcase(n, g) for g in globs)}


class Core:
    def __init__(self, board, config):
        self.b, self.c = board, config['core']
        wrong = set(self.c) - {'board', 'parts', 'nets', 'at', 'refs'}
        if wrong or 'board' not in self.c or not (self.c.get('parts') or self.c.get('nets')):
            raise ValueError('"core" needs "board" and "parts" or "nets"' + (f', and does not know {", ".join(sorted(wrong))}' if wrong else ''))
        self.old = o = read(self.c['board'])
        self.gap = config.get('rules', {}).get('clearance', 0.1)
        self.new_ref = lambda r: self.c.get('refs', {}).get(r, r)
        idle = {n for n in o.nets if n.startswith('unconnected-')}
        self.whole = _any(set(o.nets) - idle, self.c.get('nets', ()))
        self.inner = _any(o.parts, self.c.get('parts', ()))     # the copper between these
        self.parts = self.inner | {p.ref for n in self.whole for p in o.of(n)[2]}
        self.wrong = [(f'nothing {g}', f'nothing on {os.path.basename(o.path)} is called {g}') for k, names in (('parts', o.parts), ('nets', o.nets))
                      for g in self.c.get(k, ()) if not _any(names, [g])]
        self.was, self.now = poses(o), poses(board)
        self.at = self._where()
        self.names = self._names()
        self.tracks, self.vias = self._copper()

    # ---- where it went
    def _where(self):
        if 'at' in self.c:
            dx, dy, turn = [*self.c['at'], 0][:3]
            return float(dx), float(dy), float(turn)
        votes = collections.Counter()
        for r in self.parts:
            if self.new_ref(r) in self.now:
                x, y, a, *_ = self.now[self.new_ref(r)]
                turn = _turned(a - self.was[r][2])
                u, v = self._turn(self.was[r][0], self.was[r][1], turn)
                votes[round(x - u, 2) + 0.0, round(y - v, 2) + 0.0, round(turn, 1) + 0.0] += 1
        return votes.most_common(1)[0][0] if votes else (0.0, 0.0, 0.0)

    @staticmethod
    def _turn(x, y, turn):
        c, s = math.cos(math.radians(turn)), math.sin(math.radians(turn))
        return x * c + y * s, y * c - x * s

    def put(self, p):
        x, y = self._turn(p[0], p[1], self.at[2])
        return x + self.at[0], y + self.at[1]

    def pose(self, r):
        return *self.put(self.was[r][:2]), _turned(self.was[r][2] + self.at[2])

    def stands(self, r):
        """is this part of the old board at its place on the new one?"""
        if self.new_ref(r) not in self.now:
            return False
        (x, y, a), (u, v, e, *_) = self.pose(r), self.now[self.new_ref(r)]
        return math.dist((x, y), (u, v)) < NEAR and abs(_turned(a - e)) < 0.1

    # ---- what its nets are called now
    def _names(self):
        """{old net: new net}; what does not fit goes on self.wrong"""
        have, out = {(p.ref, p.num): p.net for p in self.b.pads}, {}
        for net in self.old.nets:
            pads = [p for p in self.old.of(net)[2] if p.ref in (self.parts if net in self.whole else self.inner)]
            new = {have.get((self.new_ref(p.ref), p.num)) for p in pads if self.new_ref(p.ref) in self.now}
            if not new or net.startswith('unconnected-'):
                continue
            if len(new) > 1 or not [n for n in new if n]:
                self.wrong.append((f'net {net}', f'{net} of the old board is ' + (' and '.join(sorted(n or 'no net' if n is not None else 'a missing pad' for n in new)))
                                   + ' on the new one: its copper was not taken over'))
            else:
                out[net] = new.pop()
        return out

    # ---- its copper
    def _copper(self):
        tracks, vias, turns = [], [], []
        stays = [p.shape for r in self.parts for p in self.old.parts[r]]
        area = MultiPoint([q for g in stays for q in g.envelope.exterior.coords]).convex_hull if stays else Point()
        here = {self.new_ref(r) for r in self.parts}
        new = [p.shape for p in self.b.pads if p.ref not in here]
        self.others = STRtree(new) if new else None
        for net in sorted(self.names, key=lambda n: (any(k[1] == n for k in self.old.fills), n)):       # poured nets last
            pads = [p for p in self.old.of(net)[2] if p.ref in (self.parts if net in self.whole else self.inner)]
            t, v = self._between(net, pads, area, turns)
            tracks += t
            vias += v
            turns += [(net, Point(q.x, q.y)) for q in v]
        return tracks, vias

    def _between(self, net, pads, area, turns):
        """tracks and vias of an old net that join these pads, or lead from one into a pour.  Ground vias among the parts stay too
        where they stand alone or beside a layer change of the core, unless a new part needs the place"""
        b = self.old
        ts, vs, _ = b.of(net)
        poured = {l: b.fill(l, net) for l in b.layers if b.fills.get((l, net))}
        items = [({t.layer}, t.line.buffer(t.width / 2)) for t in ts] + [(set(v.layers), Point(v.x, v.y).buffer(v.size / 2)) for v in vs] + \
            [(set(p.layers), p.shape) for p in pads]
        nt, nv = len(ts), len(vs)
        if not items:
            return [], []
        tree = STRtree([g for _, g in items])

        def touching(layers, g, me):
            return {j for j in map(int, tree.query(g, 'dwithin', 1e-3)) if j != me and items[j][0] & layers}
        # a piece that reaches no pad of the core belongs to others
        near = [touching(l, g, i) for i, (l, g) in enumerate(items)]
        seen, todo = set(), list(range(nt + nv, len(items)))
        if poured:
            at = [(k, v, Point(v.x, v.y)) for k, v in enumerate(vs)]
            todo += [nt + k for k, v, q in at if (area.covers(q) and not near[nt + k] or any(n != net and q.distance(t) < 3.0 for n, t in turns))
                     and not (self.others and len(self.others.query(Point(self.put((v.x, v.y))).buffer(v.size / 2), 'dwithin', self.gap)))]
        while todo:
            i = todo.pop()
            if i not in seen:
                seen.add(i)
                todo += near[i] - seen
        keep = {i for i in seen if i < nt + nv}
        # then cut back every end that leads nowhere
        ends = [[touching({t.layer}, Point(q).buffer(1e-3), i) for q in (t.line.coords[0], t.line.coords[-1])] for i, t in enumerate(ts)]
        in_pour = [[t.layer in poured and poured[t.layer].distance(Point(q)) < 1e-3 for q in (t.line.coords[0], t.line.coords[-1])] for t in ts]
        solid = set(range(nt + nv, len(items)))

        def held(i):
            if i < nt:
                return all(w or near_end & (keep | solid) for near_end, w in zip(ends[i], in_pour[i]))
            on = near[i] & (keep | solid)
            lays = {l for j in on for l in items[j][0] & items[i][0]} | {l for l in poured if l in items[i][0] and poured[l].intersects(items[i][1])}
            return bool(on & solid) or len(lays) > 1
        todo = set(keep)
        while todo:
            i = todo.pop()
            if i in keep and not held(i):
                keep.discard(i)
                todo |= near[i] & keep
        return [ts[i] for i in sorted(keep) if i < nt], [vs[i - nt] for i in sorted(keep) if i >= nt]

    def laid(self):
        """the same copper as it has to lie on the new board: ([(net, layer, width, line, old track)], [(net, x, y, old via)])"""
        return [(self.names[t.net], t.layer, t.width, LineString([self.put(q) for q in t.line.coords]), t) for t in self.tracks], \
            [(self.names[v.net], *self.put((v.x, v.y)), v) for v in self.vias]

    def missing(self):
        """what of laid() is not there"""
        tracks, vias = self.laid()
        have = collections.defaultdict(list)
        for t in self.b.tracks:
            for q in (t.line.coords[0], t.line.coords[-1]):
                have[t.net, t.layer, round(q[0], 1), round(q[1], 1)].append(t)

        def there(net, layer, w, line):
            (x, y), z = line.coords[0], line.coords[-1]
            same = lambda p, q: math.dist(p, (x, y)) < NEAR and math.dist(q, z) < NEAR
            around = (t for i in (-.1, 0, .1) for j in (-.1, 0, .1) for t in have.get((net, layer, round(x + i, 1), round(y + j, 1)), ()))
            return any(abs(t.width - w) < 1e-3 and abs(t.line.length - line.length) < NEAR and
                       (same(t.line.coords[0], t.line.coords[-1]) or same(t.line.coords[-1], t.line.coords[0])) for t in around)
        return [t for t in tracks if not there(*t[:4])], \
            [v for v in vias if not any(math.dist((q.x, q.y), v[1:3]) < NEAR and abs(q.size - v[3].size) < 1e-3 and q.layers[0] == v[3].layers[0]
                                        and q.layers[-1] == v[3].layers[-1] for q in self.b.of(v[0])[1])]

    # ---- bring it over
    def carry(self, path, move=True):
        """write the new board with the core on it, locked.  Returns (parts moved, tracks, vias).  Run findings() on the result."""
        b, text, edits, moved = self.b, self.b.text, [], []
        lock = '(locked yes)' if int((kid(b.tree, 'version') or [0, '0'])[1]) >= 20240108 else ''
        for r in sorted(self.parts):
            if self.new_ref(r) not in self.now:
                continue
            *_, turn, layer, f = self.now[self.new_ref(r)]
            if not self.stands(r) and move and layer == self.was[r][3] and not kids(f, 'zone'):
                x, y, a = self.pose(r)
                at = kid(f, 'at')
                edits.append((at.start, at.end, f'(at {x:.4f} {y:.4f} {a:g})'))
                for d in kids(f, 'pad'):                                        # a pad's angle counts from the board, not from its part
                    q = kid(d, 'at')
                    e = _turned((float(q[3]) if len(q) > 3 else 0.0) + a - turn)
                    edits.append((q.start, q.end, f'(at {q[1]} {q[2]} {e:g})'))
                moved.append(self.new_ref(r))
            if lock and not kid(f, 'locked'):
                at = kid(f, 'layer')
                edits.append((at.end, at.end, ' ' + lock))
        for a, e, new in sorted(edits, key=lambda q: q[:2], reverse=True):
            text = text[:a] + new + text[e:]
        tracks, vias = self.missing()
        tracks = [t for t in tracks if t[1] in b.layers]
        vias = [v for v in vias if {v[3].layers[0], v[3].layers[-1]} <= set(b.layers)]
        new, xy = [], lambda q: '{:.4f} {:.4f}'.format(*self.put(q))
        for net, layer, w, _, t in tracks:
            s = parse(self.old.text[slice(*t.span)])
            at = ' '.join(f'({k} {xy([float(v) for v in kid(s, k)[1:3]])})' for k in ('start', 'mid', 'end') if kid(s, k))
            new.append(f'\t({s[0]} {at} (width {w:g}) {lock} (layer "{layer}") {b._net_ref(net)})')
        for net, x, y, v in vias:
            new.append(f'\t(via{" blind" if len(v.layers) < len(self.old.layers) else ""} (at {x:.4f} {y:.4f}) (size {v.size:g}) (drill {v.drill:g}) '
                       f'(layers "{v.layers[0]}" "{v.layers[-1]}") {lock} {b._net_ref(net)})')
        end = text.rstrip().rfind(')')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(text[:end] + '\n'.join(new) + '\n)\n')
        return moved, len(tracks), len(vias)

    # ---- is it still the same
    def findings(self):
        """(key, number, text, x, y) of what is not as it was"""
        for key, text in self.wrong:
            yield key, 1, text, None, None
        o, b = self.old, self.b
        for l in (o.layers[0], o.layers[-2]) if o.stackup_given and b.stackup_given and len(o.layers) > 1 else ():
            (h, e), (g, d) = o.dielectric[l], b.dielectric.get(l, (0, 0))
            if abs(h - g) > 0.05 * h or abs(e - d) > 0.05 * e:
                yield f'stackup {l}', g, f'below {l} there is {g:.3f} mm of er {d:.2f}, the older board has {h:.3f} mm of {e:.2f}: its impedances no longer hold', None, None
        for r in sorted(self.parts):
            n = self.new_ref(r)
            if n not in self.now:
                yield f'part {n}', 1, f'{n} of the core is not on the board', None, None
            elif self.now[n][3] != self.was[r][3]:
                yield f'part {n}', 1, f'{n} is on the other side than on the old board', *self.now[n][:2]
            elif not self.stands(r):
                x, y, a = self.pose(r)
                u, v, e, *_ = self.now[n]
                yield f'part {n}', math.dist((x, y), (u, v)), f'{n} stands at {u:.2f}, {v:.2f} turned {e:g}, the core wants {x:.2f}, {y:.2f} turned {a:g}', u, v
            else:
                mine = [p for p in self.b.parts[n]]
                off = [p.num for p in self.old.parts[r] if not any(q.num == p.num and q.layers[:1] == p.layers[:1] and
                       math.dist((q.x, q.y), self.put((p.x, p.y))) < NEAR and abs(q.shape.area - p.shape.area) < 0.01 + 0.02 * p.shape.area for q in mine)]
                if off:
                    yield f'part {n}', len(off), f'{n} has another footprint than on the old board, see pad {", ".join(off[:4])}', *self.now[n][:2]
        tracks, vias = self.missing()
        lost = collections.defaultdict(list)
        for net, *_, line, _ in tracks:
            lost[net].append(line.centroid)
        for net, x, y, _ in vias:
            lost[net].append(Point(x, y))
        for net, at in sorted(lost.items()):
            yield f'copper {net}', len(at), f'{len(at)} tracks and vias of {net} are not as on the old board', at[0].x, at[0].y
        yield from self._clash()

    def _clash(self):
        """taken over copper too close to what is new: parts from elsewhere, other tracks, the board's edge"""
        tracks, vias = self.laid()
        mine = [(n, {l}, g.buffer(w / 2)) for n, l, w, g, _ in tracks] + [(n, set(v.layers), Point(x, y).buffer(v.size / 2)) for n, x, y, v in vias]
        if not mine:
            return
        core = {self.new_ref(r) for r in self.old.parts if r in self.parts or self.stands(r)}      # one that stands as it did was no clash before
        tree, seen = STRtree([g for *_, g in mine]), set()
        others = [(p.net, set(p.layers) if p.plated or not p.drill else set(self.b.layers), p.shape, f'{p.ref}.{p.num}') for p in self.b.pads if p.ref not in core]
        others += [(None, set(l), g, 'an area without tracks') for g, l, no, _ in self.b.keepouts if no]
        for net, layers, g, what in others:
            for i in map(int, tree.query(g, 'dwithin', self.gap - 0.002)):
                if mine[i][0] != net and mine[i][1] & layers and (mine[i][0], what) not in seen:
                    if net is None and mine[i][2].intersection(g).area < 1e-3:
                        continue
                    seen.add((mine[i][0], what))
                    yield f'clash {mine[i][0]} {what}', mine[i][2].distance(g), f'{what} is {mine[i][2].distance(g):.2f} mm from copper of {mine[i][0]} that belongs to the core', \
                        g.centroid.x, g.centroid.y
        if not self.b.edges.is_empty:
            inside = self.b.edges.convex_hull
            for net, _, g in mine:
                if net not in seen and (self.b.edges.distance(g) < 0.2 or not inside.covers(g)):
                    seen.add(net)
                    yield f'clash {net} edge', self.b.edges.distance(g), f'copper of {net} that belongs to the core is at or over the board edge', g.centroid.x, g.centroid.y

    # ---- length and layer changes against the old board
    def compare(self, pairs, fast):
        """[(what, [(net, old mm, new mm)], [(net, old vias, new vias)], same ends)] of the fast lines that both boards have"""
        back, out = {n: o for o, n in self.names.items()}, []
        refs = {self.new_ref(r): r for r in self.old.parts}
        alone = sorted(set(fast) - {n for p in pairs for n in p})
        for nets in [tuple(p) for p in pairs] + [(n,) for n in alone]:
            olds = [back.get(n, n) for n in nets]
            if not all(self.old.of(o)[0] and len({p.ref for p in self.old.of(o)[2]}) > 1 for o in olds):
                continue
            there = lambda b, n: {p.ref for p in b.of(n)[2]}
            here = set.intersection(*(there(self.b, n) for n in nets))
            once = set.intersection(*(there(self.old, o) for o in olds))
            both = sorted(r for r in here if refs.get(r) in once)
            vias = [(n, len(self.old.of(o)[1]), len(self.b.of(n)[1])) for n, o in zip(nets, olds)]
            rows = []
            for i, a in enumerate(both):
                for z in both[i + 1:]:
                    row = [(n, self.old.graph(o).length(refs[a], refs[z]), self.b.graph(n).length(a, z)) for n, o in zip(nets, olds)]
                    if all(d < math.inf for _, d, _ in row):
                        rows.append((f'{a}-{z}', row, vias, True))
            if not rows:                                                        # leads to another part now
                far = lambda b, n, ends: max((d for i, a in enumerate(sorted(ends)) for z in sorted(ends)[i + 1:]
                                              for d in [b.graph(n).length(a, z)] if d < math.inf), default=math.inf)
                rows = [(f'{"-".join(sorted(here))}, was {"-".join(sorted(once))}',
                         [(n, far(self.old, o, once), far(self.b, n, here)) for n, o in zip(nets, olds)], vias, False)]
            out += rows
        return out
