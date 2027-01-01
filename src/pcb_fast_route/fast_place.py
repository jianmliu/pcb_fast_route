"""fast_place.py -- Custom simulated-annealing PCB placement optimizer (inspired by KiCadRoutingTools py_placer).

Optimizes movable component positions & 0/90/180/270-degree orientations for routability:
  1. Signal MST wirelength (exact pad coordinates, so 180-deg flips uncross 2-pin passives!)
  2. Power rail & ground weighted wirelength (0.3 / 0.02)
  3. Signal ratsnest edge-crossing penalty (2.0 / crossing)
  4. Fine-pitch IC front fanout halo (reserves escape room around U_P4, U_ADC, U_DAC, U_KBD, U_CHG, U_VSPN, J_Q5)
  5. 1.0 mm 2D routing congestion grid (spreads net bbox demand against available layers & keepouts)
  6. Decoupling cap proximity to matched supply pins (hard penalty > 4.0 mm)
  7. Hard legality: locked mechanical anchors & PREWIRE-touched parts never move; AUDIO_IN stays in AUDIO_REGION;
     non-audio stays outside GAP_BAND; zero courtyard overlaps; zero PREWIRE copper clearance violations.
  8. Post-anneal deterministic fanout-clearance repair pass (nudges any passive grazing PREWIRE copper).

Usage:
  PYTHONPATH=.:tools/pcb python tools/pcb/fast_place.py [--seeds 4] [--iters 25000] [--out hardware/assistant_p4bare/place_opt.json]
"""
import argparse
import collections
import concurrent.futures
import json
import math
import os
import random
import time

import numpy as np
from shapely.geometry import LineString, Point, Polygon, box as sbox
from shapely.ops import unary_union

try:
    from . import cap_owner, owner
except ImportError:                                         # run as a script
    import cap_owner
    import owner


GRID = 0.25  # placement snap grid (mm)


def _seg_cross(ax, ay, bx, by, cx, cy, dx, dy):
    """Fast 2D proper segment intersection test (excludes shared endpoints)."""
    if (ax == cx and ay == cy) or (ax == dx and ay == dy) or (bx == cx and by == cy) or (bx == dx and by == dy):
        return False
    if max(ax, bx) <= min(cx, dx) or max(cx, dx) <= min(ax, bx):
        return False
    if max(ay, by) <= min(cy, dy) or max(cy, dy) <= min(ay, by):
        return False
    d1 = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)
    d2 = (bx - ax) * (dy - ay) - (by - ay) * (dx - ax)
    if (d1 >= 0 and d2 >= 0) or (d1 <= 0 and d2 <= 0):
        return False
    d3 = (dx - cx) * (ay - cy) - (dy - cy) * (ax - cx)
    d4 = (dx - cx) * (by - cy) - (dy - cy) * (bx - cx)
    return (d3 > 0 and d4 < 0) or (d3 < 0 and d4 > 0)


def _mst_edges(pts):
    """Prim's Manhattan MST edges [(x0, y0, x1, y1), ...] and total Manhattan length for small point sets."""
    n = len(pts)
    if n <= 1:
        return [], 0.0
    if n == 2:
        (x0, y0), (x1, y1) = pts[0], pts[1]
        return [(x0, y0, x1, y1)], abs(x1 - x0) + abs(y1 - y0)
    in_t = [False] * n
    in_t[0] = True
    best_d = [abs(pts[i][0] - pts[0][0]) + abs(pts[i][1] - pts[0][1]) for i in range(n)]
    best_p = [0] * n
    edges = []
    total = 0.0
    for _ in range(n - 1):
        u = -1
        md = 1e18
        for i in range(n):
            if not in_t[i] and best_d[i] < md:
                md = best_d[i]
                u = i
        if u < 0:
            break
        in_t[u] = True
        p = best_p[u]
        edges.append((pts[p][0], pts[p][1], pts[u][0], pts[u][1]))
        total += md
        ux, uy = pts[u]
        for i in range(n):
            if not in_t[i]:
                d = abs(pts[i][0] - ux) + abs(pts[i][1] - uy)
                if d < best_d[i]:
                    best_d[i] = d
                    best_p[i] = u
    return edges, total


class PlacementProblem:
    def __init__(self):
        # Load baseline placement without place_opt.json
        os.environ['USE_PLACE_OPT'] = '0'
        from hardware.assistant_p4bare import board as B, mainboard as A, mech as M, place as P, route as R

        self.M = M
        self.B = B
        self.P = P
        self.R = R
        self.NETS = A.NETS
        self.POWER_NETS = R.POWER_NETS
        self.PLANES = set(R.PLANES)
        self.AUDIO_PARTS = set(P.AUDIO_PARTS)
        self.AUDIO_IN = set(P.AUDIO_IN)
        self.PIN_TARGETS = dict(P.PIN_TARGETS)
        self.base_placed = P.place()
        self.occ = P._blocked_masks()

        # Precompute footprint variants (rot in 0, 90, 180, 270) for every part
        self.fps = {}
        self.court_rel = {}  # (ref, rot) -> (x0, y0, x1, y1)
        self.pad_rel = {}    # (ref, rot) -> {pin: (dx, dy, w, h, drill)}
        for ref, (x, y, rot, side, fp) in self.base_placed.items():
            for r_ang in (0, 90, 180, 270):
                f = P.footprint(ref, r_ang, side)
                self.fps[(ref, r_ang)] = f
                self.court_rel[(ref, r_ang)] = f.court
                self.pad_rel[(ref, r_ang)] = {q[0]: (q[1], q[2], q[4], q[5], q[6]) for q in f.pads}

        # Identify locked parts: ANCHORS + any part touched by PREWIRE tracks/vias
        pre_tr_by_L = collections.defaultdict(list)
        for n, L, pts, w in R.PREWIRE['tracks']:
            if len(pts) >= 2:
                pre_tr_by_L[L].append((n, LineString(pts).buffer(w / 2.0 + 0.14)))
        pre_vias = [(n, Point(vx, vy).buffer(R.VIA[0] / 2.0 + 0.14)) for n, vx, vy in R.PREWIRE['vias']]

        self.prewire_tr = pre_tr_by_L
        self.prewire_vi = pre_vias
        # Combined prewire copper polygon per layer (for fast foreign clearance check)
        self.prewire_union_B = unary_union([g for _, g in pre_tr_by_L[1]] + [g for _, g in pre_vias]) if (pre_tr_by_L[1] or pre_vias) else None
        self.prewire_union_F = unary_union([g for _, g in pre_tr_by_L[0]] + [g for _, g in pre_vias]) if (pre_tr_by_L[0] or pre_vias) else None

        pre_nets = {n for n, *_ in R.PREWIRE['tracks']} | {n for n, *_ in R.PREWIRE['vias']}
        # Lock ANCHORS + any part that has a pad on a hand-drawn critical net (DSI/CSI/USB/SD/SDIO/I2S/ring/fanout)
        # Exclude GND/AGND/power nets from locking passives unless a prewire track actually terminates on that part's pad!
        self.locked = set(P.ANCHORS.keys())
        for ref, (x, y, rot, side, fp) in self.base_placed.items():
            if ref in self.locked:
                continue
            L = 1 if side == 'B' else 0
            for q in fp.pads:
                px, py = x + q[1], y + q[2]
                pg = sbox(px - q[4] / 2.0, py - q[5] / 2.0, px + q[4] / 2.0, py + q[5] / 2.0).buffer(0.05)
                # Lock if any prewire track endpoint is inside this pad
                for n, tL, pts, _ in R.PREWIRE['tracks']:
                    if tL == L and (pg.contains(Point(pts[0])) or pg.contains(Point(pts[-1]))):
                        self.locked.add(ref)
                        break
                if ref in self.locked:
                    break

        self.movable = sorted(r for r in self.base_placed if r not in self.locked)

        # Build net connectivity: net -> [(ref, pin), ...]
        self.part_nets = collections.defaultdict(set)
        self.net_list = []
        self.net_kind = {}  # 'sig', 'pwr', 'gnd'
        for n, mem in sorted(self.NETS.items()):
            if len(mem) < 2:
                continue
            self.net_list.append(n)
            if n in self.PLANES:
                self.net_kind[n] = 'gnd'
            elif n in self.POWER_NETS:
                self.net_kind[n] = 'pwr'
            else:
                self.net_kind[n] = 'sig'
            for ref, pin in mem:
                self.part_nets[ref].add(n)

        # Fine-pitch IC front halos (locked ICs on B.Cu that need fanout escape room)
        # (ref, x0, y0, x1, y1, halo_depth_mm)
        halo_specs = {
            'U_P4': 1.5,
            'U_ADC': 1.0,
            'U_DAC': 1.0,
            'U_KBD': 0.9,
            'U_CHG': 0.9,
            'U_VSPN': 0.8,
            'J_Q5': 1.0,
        }
        self.halos = []
        for ref, depth in halo_specs.items():
            if ref in self.base_placed:
                x, y, rot, side, fp = self.base_placed[ref]
                c = fp.court
                self.halos.append((ref, side, x + c[0], y + c[1], x + c[2], y + c[3], depth))

        # Decap targets: parts in PIN_TARGETS + 2-pin caps connected to GND/AGND and a power rail
        self.decap_targets = {}  # ref -> (target_ref, target_x, target_y, max_mm)
        for ref, (tr, tp) in self.PIN_TARGETS.items():
            if ref in self.movable and tr in self.base_placed:
                tx, ty, trot, _, tfp = self.base_placed[tr]
                q = next(q for q in tfp.pads if q[0] == tp)
                self.decap_targets[ref] = (tr, tx + q[1], ty + q[2], 3.8)
        # Every other capacitor goes to the chip it belongs to (cap_owner.py; a design module states them in CAP_OWNERS).
        # Never to the nearest chip on its rail: on a wrong start that keeps the capacitor where it is wrong.
        stated = {r: f'{t}.{p}' for r, (t, p) in self.PIN_TARGETS.items() if r.startswith('C_')}
        stated.update(getattr(P, 'CAP_OWNERS', {}))
        grounds = {n for n in self.NETS if cap_owner.GROUND.search(n)}          # PLANES may hold a supply too
        self.cap_owners, self.cap_unknown = cap_owner.owners(self.NETS, grounds, stated)
        # and the other small parts to theirs (owner.py; stated in PART_OWNERS, pin types in PIN_TYPES); pull-ups may stand anywhere
        self.part_owners, self.part_groups, self.part_unknown = owner.owners(
            self.NETS, grounds, set(self.POWER_NETS) - grounds, getattr(P, 'PART_OWNERS', {}),
            {r: getattr(q, 'value', '') for r, q in A.PARTS.items()}, getattr(P, 'PIN_TYPES', {}))
        for ref, own in {**self.cap_owners, **self.part_owners}.items():
            if getattr(own, 'role', '') in ('pull', 'lamp'):
                continue
            if ref in self.decap_targets or ref not in self.movable or own.chip not in self.locked:
                continue
            pts = []
            cx, cy, crot, _, cfp = self.base_placed[own.chip]
            for _, pin in cap_owner.spots(self.NETS, ref, own, grounds):
                q = next(q for q in cfp.pads if q[0] == pin)
                pts.append((cx + q[1], cy + q[2]))
            if pts:
                bx, by = self.base_placed[ref][0], self.base_placed[ref][1]
                x, y = min(pts, key=lambda t: (t[0] - bx) ** 2 + (t[1] - by) ** 2)      # one of the owner's own pins
                self.decap_targets[ref] = (own.chip, x, y, owner.LIMITS.get(getattr(own, 'role', ''), 4.5))
        if self.cap_unknown:
            print('capacitors whose chip is unknown (state them in CAP_OWNERS):', ', '.join(self.cap_unknown))
        if self.part_unknown:
            print('other parts whose owner is unknown (state them in PART_OWNERS):', ', '.join(sorted(self.part_unknown)))

        # Precompute static occupancy grids (with locked parts stamped) for fast O(1) legality checks
        self.static_occ = {}
        for side in ('F', 'B'):
            o = P.Occupancy()
            o.g = self.occ[side].g.copy()
            self.static_occ[side] = o
        _collar = {'U_ADC': 0.55, 'U_DAC': 0.55, 'U_CHG': 0.7, 'U_GAUGE': 0.6, 'U_KBD': 0.7}
        for ref in self.locked:
            x, y, rot, side, fp = self.base_placed[ref]
            c = fp.court
            m = _collar.get(ref, 0.0)
            self.static_occ[side].take((x + c[0] - m, y + c[1] - m, x + c[2] + m, y + c[3] + m))
            other = 'F' if side == 'B' else 'B'
            for q in fp.pads:
                if q[6] > 0:
                    self.static_occ[other].take((x + q[1] - q[4] / 2, y + q[2] - q[5] / 2,
                                                 x + q[1] + q[4] / 2, y + q[2] + q[5] / 2))
            for hx, hy, d in fp.npth:
                self.static_occ[other].take((x + hx - d / 2 - 0.2, y + hy - d / 2 - 0.2,
                                             x + hx + d / 2 + 0.2, y + hy + d / 2 + 0.2))
        # Also reserve i2s.OUT / i2s.IN vias on B.Cu
        from hardware.assistant_p4bare import i2s as _i2s
        for vx, vy in (*_i2s.OUT.values(), *_i2s.IN.values()):
            self.static_occ['B'].take((vx - 0.45, vy - 0.45, vx + 0.45, vy + 0.45))

        # Hard PIN_TARGETS distance limit (matches test_core_passives_at_their_pins: <= 5.2 HF / 9.5 bulk)
        self.pin_hard_lim = {}
        for ref, (tr, tp) in self.PIN_TARGETS.items():
            if tr in self.base_placed:
                tx, ty, _, _, tfp = self.base_placed[tr]
                q = next(q for q in tfp.pads if q[0] == tp)
                hf = any(v in A.PARTS[ref].value for v in ('100nF', '10nF', '22pF'))
                self.pin_hard_lim[ref] = (tx + q[1], ty + q[2], 5.2 if hf else 9.5)
        # Board interior polygon (0.30 mm copper-to-edge clearance, avoiding KRT report §7.4 TP_LED_K bug)
        self.edge_safe = Polygon(B.OUTLINE).buffer(-0.30)
        self.audio_bounds = Polygon([P.pcb(x, y) for x, y in M.AUDIO_REGION]).bounds
        self.board_bounds = (1.5, 1.5, M.W - 1.5, M.H - 1.5)

        # Precompute 2.0 mm coarse congestion capacity grid (40 x 72 cells)
        self.cg_step = 2.0
        self.cg_nx = int(math.ceil(M.W / self.cg_step))
        self.cg_ny = int(math.ceil(M.H / self.cg_step))
        self.cg_cap = np.full((self.cg_nx, self.cg_ny), 14.0, dtype=np.float64)
        # Reduce capacity where LAYER_KEEPOUTS or GAP_BAND sit
        for Lname, poly in R.LAYER_KEEPOUTS:
            p = Polygon(poly)
            bx0, by0, bx1, by1 = p.bounds
            ix0, ix1 = max(0, int(bx0 / self.cg_step)), min(self.cg_nx - 1, int(bx1 / self.cg_step))
            iy0, iy1 = max(0, int(by0 / self.cg_step)), min(self.cg_ny - 1, int(by1 / self.cg_step))
            for ix in range(ix0, ix1 + 1):
                for iy in range(iy0, iy1 + 1):
                    if p.contains(Point((ix + 0.5) * self.cg_step, (iy + 0.5) * self.cg_step)):
                        self.cg_cap[ix, iy] = max(2.0, self.cg_cap[ix, iy] - 4.0)

    def prewire_clear(self, ref, x, y, rot, side):
        """Check that no pad of (ref, x, y, rot, side) violates 0.12 mm clearance to foreign PREWIRE copper."""
        pu = self.prewire_union_B if side == 'B' else self.prewire_union_F
        if pu is None:
            return True
        pads = self.pad_rel[(ref, rot)]
        # Fast coarse reject using courtyard
        c = self.court_rel[(ref, rot)]
        cbox = sbox(x + c[0] - 0.15, y + c[1] - 0.15, x + c[2] + 0.15, y + c[3] + 0.15)
        if not pu.intersects(cbox):
            return True
        # Detailed per-pad foreign check
        L = 1 if side == 'B' else 0
        for pin, (dx, dy, pw, ph, dr) in pads.items():
            pnet = None
            for n in self.part_nets[ref]:
                if (ref, pin) in self.NETS[n]:
                    pnet = n
                    break
            pg = sbox(x + dx - pw / 2.0, y + dy - ph / 2.0, x + dx + pw / 2.0, y + dy + ph / 2.0)
            for n, tg in self.prewire_tr[L]:
                if n != pnet and pg.intersects(tg):
                    return False
            for n, vg in self.prewire_vi:
                if n != pnet and pg.intersects(vg):
                    return False
        return True

    def is_static_legal(self, ref, x, y, rot, side):
        c = self.court_rel[(ref, rot)]
        box = (x + c[0], y + c[1], x + c[2], y + c[3])
        if not self.static_occ[side].free(box):
            return False
        if ref not in self.AUDIO_PARTS and not self.occ['audio'].free(box):
            return False
        if ref in self.AUDIO_IN and not self.occ['audio_out'].free(box):
            return False
        if ref in self.pin_hard_lim:
            tx, ty, lim = self.pin_hard_lim[ref]
            if min(math.hypot(x + dx - tx, y + dy - ty) for dx, dy, *_ in self.pad_rel[(ref, rot)].values()) > lim:
                return False
        # Board-edge copper clearance (>= 0.30 mm for every pad, avoiding KRT §7.4 TP_LED_K bug)
        for dx, dy, pw, ph, _ in self.pad_rel[(ref, rot)].values():
            if not self.edge_safe.contains(sbox(x + dx - pw / 2.0, y + dy - ph / 2.0,
                                                x + dx + pw / 2.0, y + dy + ph / 2.0)):
                return False
        if not self.prewire_clear(ref, x, y, rot, side):
            return False
        return True

    def _box(self, ref, x, y, rot, pad=None):
        if pad is None:
            pad = 0.05 if ref in self.PIN_TARGETS else (0.22 if ref in self.movable else 0.0)
        c = self.court_rel[(ref, rot)]
        return (x + c[0] - pad, y + c[1] - pad, x + c[2] + pad, y + c[3] + pad)

    def _overlap_any(self, ref, box, side, boxes):
        x0, y0, x1, y1 = box
        for r2, (s2, b2) in boxes.items():
            if r2 == ref or s2 != side:
                continue
            if x0 < b2[2] and b2[0] < x1 and y0 < b2[3] and b2[1] < y1:
                return True
        return False

    def evaluate(self, pose):
        """Full multi-term KRT-inspired routability cost."""
        # 1. Wirelength + signal MST edges + congestion demand
        sig_wl = 0.0
        pwr_wl = 0.0
        gnd_wl = 0.0
        sig_edges = []
        cong = np.zeros((self.cg_nx, self.cg_ny), dtype=np.float64)
        inv_cg = 1.0 / self.cg_step

        for n in self.net_list:
            kind = self.net_kind[n]
            pts = []
            for ref, pin in self.NETS[n]:
                x, y, rot, _ = pose[ref]
                dx, dy, *_ = self.pad_rel[(ref, rot)][pin]
                pts.append((x + dx, y + dy))
            edges, wl = _mst_edges(pts)
            if kind == 'sig':
                sig_wl += wl
                sig_edges.extend(edges)
            elif kind == 'pwr':
                pwr_wl += wl
            else:
                gnd_wl += wl
            if kind != 'gnd':
                for x0, y0, x1, y1 in edges:
                    ix0 = max(0, min(self.cg_nx - 1, int(min(x0, x1) * inv_cg)))
                    ix1 = max(0, min(self.cg_nx - 1, int(max(x0, x1) * inv_cg)))
                    iy0 = max(0, min(self.cg_ny - 1, int(min(y0, y1) * inv_cg)))
                    iy1 = max(0, min(self.cg_ny - 1, int(max(y0, y1) * inv_cg)))
                    area = max(1, (ix1 - ix0 + 1) * (iy1 - iy0 + 1))
                    cong[ix0:ix1 + 1, iy0:iy1 + 1] += (abs(x1 - x0) + abs(y1 - y0)) / (area * self.cg_step)

        # 2. Signal ratsnest crossings (spatial-filtered O(E_local^2))
        crossings = 0
        ne = len(sig_edges)
        for i in range(ne):
            ax, ay, bx, by = sig_edges[i]
            amx, aMx = (ax, bx) if ax < bx else (bx, ax)
            amy, aMy = (ay, by) if ay < by else (by, ay)
            for j in range(i + 1, ne):
                cx, cy, dx, dy = sig_edges[j]
                if aMx <= (cx if cx < dx else dx) or (cx if cx > dx else dx) <= amx:
                    continue
                if aMy <= (cy if cy < dy else dy) or (cy if cy > dy else dy) <= amy:
                    continue
                if _seg_cross(ax, ay, bx, by, cx, cy, dx, dy):
                    crossings += 1

        # 3. Fine-pitch IC front fanout halo penalty
        halo_pen = 0.0
        for ref in self.movable:
            x, y, rot, side = pose[ref]
            c = self.court_rel[(ref, rot)]
            bx0, by0, bx1, by1 = x + c[0], y + c[1], x + c[2], y + c[3]
            dt = self.decap_targets.get(ref)
            for href, hside, hx0, hy0, hx1, hy1, depth in self.halos:
                if side != hside:
                    continue
                # Decap matched to this chip gets a tighter allowed halo (0.55 mm), others pay full depth
                d_eff = 0.55 if (dt is not None and dt[0] == href) else depth
                # Compute clearance gap between part courtyard and IC courtyard
                gx = max(hx0 - bx1, bx0 - hx1, 0.0)
                gy = max(hy0 - by1, by0 - hy1, 0.0)
                # Only penalize parts facing a pad row (not diagonally outside the corner)
                if gx == 0.0 and gy < d_eff:
                    sh = d_eff - gy
                    halo_pen += sh * sh
                elif gy == 0.0 and gx < d_eff:
                    sh = d_eff - gx
                    halo_pen += sh * sh

        # 4. Decap proximity & max-distance limits (capped at +5 mm tether radius like KRT)
        decap_cost = 0.0
        decap_lim = 0.0
        pin_ds = []
        for ref, (tr, tx, ty, lim) in self.decap_targets.items():
            x, y, rot, _ = pose[ref]
            d = math.hypot(x - tx, y - ty)
            decap_cost += d
            if d > lim:
                ex = min(5.0, d - lim)
                decap_lim += ex * ex
        for ref, (tx, ty, _) in self.pin_hard_lim.items():
            x, y, rot, _ = pose[ref]
            pin_ds.append(min(math.hypot(x + dx - tx, y + dy - ty) for dx, dy, *_ in self.pad_rel[(ref, rot)].values()))
        med_pen = 0.0
        if pin_ds:
            pin_ds.sort()
            med = pin_ds[len(pin_ds) // 2]
            if med > 2.85:
                med_pen = (med - 2.85) * 4000.0

        # 5. Congestion overflow squared
        over = np.maximum(0.0, cong - self.cg_cap)
        cong_cost = float(np.sum(over * over))

        total = (2.0 * sig_wl + 0.4 * pwr_wl + 0.02 * gnd_wl
                 + 3.0 * crossings
                 + 250.0 * halo_pen
                 + 2.5 * decap_cost + 20.0 * decap_lim + med_pen
                 + 15.0 * cong_cost)
        return total, {
            'total': round(total, 1),
            'sig_wl': round(sig_wl, 1),
            'pwr_wl': round(pwr_wl, 1),
            'crossings': crossings,
            'halo': round(halo_pen, 2),
            'decap': round(decap_cost, 1),
            'decap_lim': round(decap_lim, 2),
            'cong': round(cong_cost, 2),
        }

    def _partner_centroid(self, ref, pose):
        sx, sy, sw = 0.0, 0.0, 0.0
        for n in self.part_nets[ref]:
            if n in self.PLANES:
                continue
            w = 1.0 if self.net_kind[n] == 'sig' else 0.25
            for r2, p2 in self.NETS[n]:
                if r2 == ref:
                    continue
                x2, y2, rot2, _ = pose[r2]
                dx2, dy2, *_ = self.pad_rel[(r2, rot2)][p2]
                sx += w * (x2 + dx2)
                sy += w * (y2 + dy2)
                sw += w
        if sw <= 0:
            return pose[ref][0], pose[ref][1]
        return sx / sw, sy / sw

    def anneal(self, seed=0, iters=12000):
        rng = random.Random(seed)
        t0 = time.time()
        pose = {ref: (x, y, rot, side) for ref, (x, y, rot, side, _) in self.base_placed.items()}
        boxes = {ref: (side, self._box(ref, x, y, rot))
                 for ref, (x, y, rot, side) in pose.items()}

        # First repair any baseline part that violates prewire clearance
        self._repair_prewire_grazes(pose, boxes)

        cur_cost, cur_bd = self.evaluate(pose)
        best_cost, best_bd = cur_cost, dict(cur_bd)
        best_pose = dict(pose)

        T_start = 25.0
        T_end = 0.15
        accepted = 0

        for it in range(iters):
            frac = it / max(1, iters - 1)
            T = T_start * ((T_end / T_start) ** frac)
            step_mm = max(0.5, 8.0 * (1.0 - frac) + 0.5)

            ref = rng.choice(self.movable)
            ox, oy, orot, side = pose[ref]
            mv = rng.random()

            if mv < 0.12:
                # Pair swap of two movable parts in same domain
                same_dom = [r for r in self.movable if r != ref and (r in self.AUDIO_IN) == (ref in self.AUDIO_IN)
                            and (r in self.AUDIO_PARTS) == (ref in self.AUDIO_PARTS) and pose[r][3] == side]
                if not same_dom:
                    continue
                r2 = rng.choice(same_dom)
                x2, y2, rot2, _ = pose[r2]
                if not (self.is_static_legal(ref, x2, y2, orot, side) and self.is_static_legal(r2, ox, oy, rot2, side)):
                    continue
                b1 = self._box(ref, x2, y2, orot)
                b2 = self._box(r2, ox, oy, rot2)
                # Temporarily remove both from boxes check
                old_b1, old_b2 = boxes.pop(ref), boxes.pop(r2)
                ok = (not self._overlap_any(ref, b1, side, boxes)
                      and not self._overlap_any(r2, b2, side, boxes)
                      and not (b1[0] < b2[2] and b2[0] < b1[2] and b1[1] < b2[3] and b2[1] < b1[3]))
                if not ok:
                    boxes[ref], boxes[r2] = old_b1, old_b2
                    continue
                pose[ref], pose[r2] = (x2, y2, orot, side), (ox, oy, rot2, side)
                boxes[ref], boxes[r2] = (side, b1), (side, b2)
                nc, nbd = self.evaluate(pose)
                dc = nc - cur_cost
                if dc <= 0 or rng.random() < math.exp(-dc / T):
                    cur_cost, cur_bd = nc, nbd
                    accepted += 1
                    if nc < best_cost:
                        best_cost, best_bd, best_pose = nc, dict(nbd), dict(pose)
                else:
                    pose[ref], pose[r2] = (ox, oy, orot, side), (x2, y2, rot2, side)
                    boxes[ref], boxes[r2] = old_b1, old_b2
                continue

            if mv < 0.35:
                # Pure rotation (0/90/180/270) -- uncrosses 2-pin passives!
                nx, ny = ox, oy
                nrot = rng.choice([r for r in (0, 90, 180, 270) if r != orot])
            elif mv < 0.55:
                # Centroid jump + random jitter + random rotation
                cx, cy = self._partner_centroid(ref, pose)
                nx = round((cx + rng.uniform(-2.0, 2.0)) / GRID) * GRID
                ny = round((cy + rng.uniform(-2.0, 2.0)) / GRID) * GRID
                nrot = rng.choice((0, 90, 180, 270))
            else:
                # Local shift (+ occasional rotation)
                nx = round((ox + rng.uniform(-step_mm, step_mm)) / GRID) * GRID
                ny = round((oy + rng.uniform(-step_mm, step_mm)) / GRID) * GRID
                nrot = rng.choice((0, 90, 180, 270)) if rng.random() < 0.3 else orot

            if not self.is_static_legal(ref, nx, ny, nrot, side):
                continue
            nb = self._box(ref, nx, ny, nrot)
            if self._overlap_any(ref, nb, side, boxes):
                continue

            old_b = boxes[ref]
            pose[ref] = (nx, ny, nrot, side)
            boxes[ref] = (side, nb)
            nc, nbd = self.evaluate(pose)
            dc = nc - cur_cost
            if dc <= 0 or rng.random() < math.exp(-dc / T):
                cur_cost, cur_bd = nc, nbd
                accepted += 1
                if nc < best_cost:
                    best_cost, best_bd, best_pose = nc, dict(nbd), dict(pose)
            else:
                pose[ref] = (ox, oy, orot, side)
                boxes[ref] = old_b

        # Final deterministic rotation quench: try all 4 rotations on every movable part greedily
        pose = dict(best_pose)
        boxes = {ref: (side, self._box(ref, x, y, rot))
                 for ref, (x, y, rot, side) in pose.items()}
        cur_cost, cur_bd = best_cost, dict(best_bd)
        for ref in self.movable:
            ox, oy, orot, side = pose[ref]
            best_r = orot
            for r_ang in (0, 90, 180, 270):
                if r_ang == orot:
                    continue
                if not self.is_static_legal(ref, ox, oy, r_ang, side):
                    continue
                nb = self._box(ref, ox, oy, r_ang)
                if self._overlap_any(ref, nb, side, boxes):
                    continue
                pose[ref] = (ox, oy, r_ang, side)
                nc, nbd = self.evaluate(pose)
                if nc < cur_cost:
                    cur_cost, cur_bd, best_r = nc, nbd, r_ang
            pose[ref] = (ox, oy, best_r, side)
            boxes[ref] = (side, self._box(ref, ox, oy, best_r))

        return {
            'seed': seed,
            'cost': cur_cost,
            'breakdown': cur_bd,
            'accepted': accepted,
            'elapsed_s': round(time.time() - t0, 2),
            'pose': {ref: [round(pose[ref][0], 4), round(pose[ref][1], 4), int(pose[ref][2]), pose[ref][3]]
                     for ref in self.movable},
        }

    def _repair_prewire_grazes(self, pose, boxes):
        """Post-fanout clearance repair: nudge any movable part grazing PREWIRE copper to nearest legal pose."""
        for ref in self.movable:
            ox, oy, orot, side = pose[ref]
            if self.is_static_legal(ref, ox, oy, orot, side):
                continue
            sx, sy = (self.pin_hard_lim[ref][0], self.pin_hard_lim[ref][1]) if ref in self.pin_hard_lim else (ox, oy)
            found = False
            for r_step in range(1, 32):
                rad = r_step * GRID
                n_ang = max(8, int(2 * math.pi * r_step))
                for k in range(n_ang):
                    a = 2 * math.pi * k / n_ang
                    nx = round((sx + rad * math.cos(a)) / GRID) * GRID
                    ny = round((sy + rad * math.sin(a)) / GRID) * GRID
                    for rot in (orot, (orot + 90) % 360, (orot + 180) % 360, (orot + 270) % 360):
                        if not self.is_static_legal(ref, nx, ny, rot, side):
                            continue
                        nb = self._box(ref, nx, ny, rot)
                        if not self._overlap_any(ref, nb, side, boxes):
                            pose[ref] = (nx, ny, rot, side)
                            boxes[ref] = (side, nb)
                            found = True
                            break
                    if found:
                        break
                if found:
                    break


def _run_seed(args):
    seed, iters = args
    prob = PlacementProblem()
    return prob.anneal(seed=seed, iters=iters)


def main():
    ap = argparse.ArgumentParser(description='Custom KRT-inspired simulated-annealing PCB placement optimizer')
    ap.add_argument('--seeds', type=int, default=4, help='Number of parallel annealing seeds')
    ap.add_argument('--iters', type=int, default=6000, help='Simulated annealing iterations per seed')
    ap.add_argument('--jobs', type=int, default=4, help='Parallel worker processes')
    ap.add_argument('--out', default='hardware/assistant_p4bare/place_opt.json', help='Output placement override JSON')
    args = ap.parse_args()

    # Evaluate baseline first
    base_prob = PlacementProblem()
    base_pose = {ref: (x, y, rot, side) for ref, (x, y, rot, side, _) in base_prob.base_placed.items()}
    _, base_bd = base_prob.evaluate(base_pose)
    print(f'Baseline ({len(base_prob.movable)} movable, {len(base_prob.locked)} locked): {base_bd}')

    if args.seeds <= 1 or args.jobs <= 1:
        results = [_run_seed((s, args.iters)) for s in range(args.seeds)]
    else:
        with concurrent.futures.ProcessPoolExecutor(max_workers=min(args.jobs, args.seeds)) as ex:
            results = list(ex.map(_run_seed, [(s, args.iters) for s in range(args.seeds)]))

    for r in results:
        print(f"  seed {r['seed']}: cost={r['cost']:.1f} (sig={r['breakdown']['sig_wl']}, cross={r['breakdown']['crossings']}, "
              f"halo={r['breakdown']['halo']}, decap={r['breakdown']['decap']}, cong={r['breakdown']['cong']}) "
              f"acc={r['accepted']} in {r['elapsed_s']}s")

    best = min(results, key=lambda r: r['cost'])
    out_data = {
        'seed': best['seed'],
        'baseline': base_bd,
        'optimized': best['breakdown'],
        'poses': best['pose'],
    }
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, 'w') as f:
        json.dump(out_data, f, indent=2, sort_keys=True)
    print(f"Wrote {args.out} (seed {best['seed']}): cost {base_bd['total']} -> {best['breakdown']['total']} "
          f"(crossings {base_bd['crossings']} -> {best['breakdown']['crossings']}, "
          f"halo {base_bd['halo']} -> {best['breakdown']['halo']})")


if __name__ == '__main__':
    main()
