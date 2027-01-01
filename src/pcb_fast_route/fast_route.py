"""Fast self-contained 45-degree Grid A* + PathFinder Rip-Up + Plane-Pad-Tap PCB router.

  PCB_DESIGN=hardware.assistant_p4bare.route python tools/pcb/fast_route.py [out_pkl]

Drop-in replacement for freeroute.py: reads the same PCB_DESIGN module and writes routed.pkl
in the exact format consumed by output.py (DRC, pours, Gerbers) and kicad_export.py (KiCad PCB).

Key design principles:
  1. 0.05 mm native grid in C (_grid_astar.c) with O(1) epoch-reset A* and ref-counted dynamic copper.
  2. Dedicated plane pad taps for PLANES nets (GND / AGND -> In2.Cu) instead of 293-pin web routing.
  3. Mincut soft-cost rip-up probe (strict=0) + PathFinder history congestion + monotonic improvement gate.
"""
import collections
import ctypes
import json
import math
import os
import pickle
import subprocess
import sys
import time

import numpy as np
from shapely.geometry import LineString, Point, Polygon, box as sbox

try:
    import route  # loads PCB_DESIGN when invoked in a board workspace
except ModuleNotFoundError:
    route = None

GRID = 0.05  # mm per grid cell (0.35 mm QFN pitch = 7 cells, 0.10 mm track = 2 cells)
NL = 3  # 0=F.Cu, 1=B.Cu, 2=In1.Cu (In2.Cu is solid GND/AGND plane)
LNAME_TO_IDX = {'F.Cu': 0, 'B.Cu': 1, 'In1.Cu': 2}
# output.py / kicad_export.py layer indices: 0=F.Cu, 1=B.Cu, 1=In1.Cu->2, 3=In2.Cu (matches!)
WALL = 0xFFFF

D = None
BOARD_W = BOARD_H = 0.0
W = H = 1
CLR = 0.10
TRACK_W = 0.10
VIA_D, VIA_DRILL = 0.50, 0.30
PLANES = {}
PLANE_SHAPES = {}
PREWIRE = {'tracks': [], 'vias': []}
VIA_IN_PAD_OK = set()


def bind_route(route_mod):
    """Bind or re-bind a board `route` module (used automatically at startup and in unit tests)."""
    global route, D, BOARD_W, BOARD_H, W, H, CLR, TRACK_W, VIA_D, VIA_DRILL
    global PLANES, PLANE_SHAPES, PREWIRE, VIA_IN_PAD_OK
    route = route_mod
    D = route.D
    BOARD_W, BOARD_H = route.BOARD_W, route.BOARD_H
    W = int(round(BOARD_W / GRID)) + 1
    H = int(round(BOARD_H / GRID)) + 1
    CLR = route.CLR
    TRACK_W = route.TRACK_W
    VIA_D, VIA_DRILL = route.VIA_D, route.VIA_DRILL
    PLANES = getattr(D, 'PLANES', {})
    PLANE_SHAPES = getattr(D, 'PLANE_SHAPES', {})
    PREWIRE = getattr(D, 'PREWIRE', {'tracks': [], 'vias': []})
    VIA_IN_PAD_OK = getattr(D, 'VIA_IN_PAD_OK', set())


if route is not None:
    bind_route(route)


def _load_lib():
    here = os.path.dirname(os.path.abspath(__file__))
    src = os.path.join(here, '_grid_astar.c')
    so = os.path.join(here, '_grid_astar.so')
    if not os.path.exists(so) or os.path.getmtime(src) > os.path.getmtime(so):
        subprocess.check_call([os.environ.get('CC', 'cc'), '-O3', '-shared', '-fPIC', src, '-o', so])
    lib = ctypes.CDLL(so)
    vp = ctypes.c_void_p
    i32 = ctypes.c_int
    u16 = ctypes.c_uint16
    p32 = ctypes.POINTER(ctypes.c_int32)
    lib.router_create.argtypes = [i32, i32, i32]
    lib.router_create.restype = vp
    lib.router_free.argtypes = [vp]
    lib.router_stamp_stat_box.argtypes = [vp, i32, i32, i32, i32, i32, u16, i32]
    lib.router_force_stat_box.argtypes = [vp, i32, i32, i32, i32, i32, u16]
    lib.router_stamp_stat_disc.argtypes = [vp, i32, i32, i32, i32, u16, i32]
    lib.router_stamp_stat_seg.argtypes = [vp, i32, i32, i32, i32, i32, i32, u16, i32]
    lib.router_stamp_stat_hole.argtypes = [vp, i32, i32, i32, u16]
    lib.router_dyn_seg.argtypes = [vp, i32, i32, i32, i32, i32, i32, i32, u16, i32]
    lib.router_dyn_via.argtypes = [vp, i32, i32, i32, i32, u16, i32]
    lib.router_bump_hist.argtypes = [vp, i32, i32, i32, i32, i32]
    lib.router_bundle.argtypes = [vp, i32]
    lib.router_window.argtypes = [vp, i32, i32, i32, i32]
    lib.router_keep_hist.argtypes = [vp, i32]
    lib.router_inside_cost.argtypes = [vp, i32]
    lib.router_beside_seg.argtypes = [vp, i32, i32, i32, i32, i32, i32]
    lib.router_cost_run.argtypes = [vp, i32, i32, i32, i32, i32]
    lib.router_set_layer_cost.argtypes = [vp, i32, i32, i32]
    lib.router_via_free.argtypes = [vp, i32, i32, u16]
    lib.router_via_free.restype = i32
    lib.router_update_hist.argtypes = [vp, i32]
    lib.router_update_hist.restype = i32
    lib.router_check_seg_conflict.argtypes = [vp, i32, i32, i32, i32, i32, u16]
    lib.router_check_seg_conflict.restype = i32
    lib.router_dearer_seg.argtypes = [vp, i32, i32, i32, i32, i32, u16, i32]
    lib.router_dearer_seg.restype = i32
    lib.router_check_via_conflict.argtypes = [vp, i32, i32, u16]
    lib.router_check_via_conflict.restype = i32
    lib.router_astar.argtypes = [vp, u16, p32, i32, p32, i32, i32, i32, i32, i32, i32, i32, p32, i32]
    lib.router_astar.restype = i32
    return lib


def gx(x):
    return int(round(x / GRID))


def gy(y):
    return int(round(y / GRID))


def mm(g):
    return round(g * GRID, 4)


def _rasterize_poly(poly, margin_mm=0.0):
    """Return (xs, ys) integer grid cells inside poly (Polygon or coord list) buffered by margin_mm."""
    from matplotlib.path import Path
    g = poly if isinstance(poly, Polygon) else Polygon(poly)
    if margin_mm != 0.0:
        g = g.buffer(margin_mm, join_style=2)
    if g.is_empty:
        return np.empty(0, dtype=np.int32), np.empty(0, dtype=np.int32)
    geoms = list(g.geoms) if hasattr(g, 'geoms') else [g]
    xs_all, ys_all = [], []
    for gg in geoms:
        if gg.is_empty or gg.geom_type != 'Polygon':
            continue
        x0, y0, x1, y1 = gg.bounds
        ix0, ix1 = max(0, int(math.floor(x0 / GRID))), min(W - 1, int(math.ceil(x1 / GRID)))
        iy0, iy1 = max(0, int(math.floor(y0 / GRID))), min(H - 1, int(math.ceil(y1 / GRID)))
        if ix0 > ix1 or iy0 > iy1:
            continue
        xg = np.arange(ix0, ix1 + 1, dtype=np.int32)
        yg = np.arange(iy0, iy1 + 1, dtype=np.int32)
        XX, YY = np.meshgrid(xg, yg)
        pts = np.column_stack((XX.ravel() * GRID, YY.ravel() * GRID))
        mask = Path(np.asarray(gg.exterior.coords)).contains_points(pts)
        for hole in gg.interiors:
            mask &= ~Path(np.asarray(hole.coords)).contains_points(pts)
        if mask.any():
            xs_all.append(XX.ravel()[mask])
            ys_all.append(YY.ravel()[mask])
    if not xs_all:
        return np.empty(0, dtype=np.int32), np.empty(0, dtype=np.int32)
    return np.concatenate(xs_all), np.concatenate(ys_all)


def _simplify_grid_path(pts):
    """Merge collinear 45/90-degree grid steps into minimal polyline vertices [(x_mm, y_mm), ...]."""
    if len(pts) <= 2:
        return [(mm(x), mm(y)) for x, y in pts]
    out = [pts[0]]
    for i in range(1, len(pts) - 1):
        x0, y0 = out[-1]
        x1, y1 = pts[i]
        x2, y2 = pts[i + 1]
        if (x1 - x0) * (y2 - y1) != (y1 - y0) * (x2 - x1):
            out.append(pts[i])
    out.append(pts[-1])
    return [(mm(x), mm(y)) for x, y in out]


def square_joints(tracks, fixed, reach=0.11):
    """Let a track run straight into the same-net track it joins instead of ending in a tiny diagonal.

    A* ends on a grid cell of the other track and may get there by one last 0.07 mm step; KiCad reports that
    step as a track with an unconnected end.  tracks: [(net, layer, points, width)], same for the result.
    fixed(net, layer, point): True where a pad or a via holds the end.  An end moves only within copper that
    the net has there already, so no clearance changes."""
    out = [(n, l, [tuple(p) for p in pts], w) for n, l, pts, w in tracks]
    by_net = collections.defaultdict(list)
    for i, (n, l, pts, _) in enumerate(out):
        if len(pts) >= 2:
            by_net[n, l].append(i)
    for i, (n, l, pts, w) in enumerate(out):
        for at_start in (True, False):
            q = pts[::-1] if at_start else list(pts)
            if len(q) < 3 or math.dist(q[-2], q[-1]) > reach or fixed(n, l, q[-1]):
                continue
            a, b, c = q[-3:]
            run = math.dist(a, b)
            if run < 1e-6:
                continue
            for k in by_net[n, l]:
                other = LineString(out[k][2])
                if k == i or other.distance(Point(c)) > 0.002 or any(math.dist(c, e) < 0.002 for e in out[k][2]):
                    continue
                far = b[0] + (b[0] - a[0]) / run * reach, b[1] + (b[1] - a[1]) / run * reach
                hit = LineString([b, far]).intersection(other)
                if hit.geom_type != 'Point' or math.dist((hit.x, hit.y), b) < 1e-6:
                    continue
                end = round(hit.x, 4), round(hit.y, 4)
                old = LineString([a, b, c]).buffer(w / 2.0).union(other.buffer(out[k][3] / 2.0)).buffer(0.001)
                if old.covers(LineString([a, end]).buffer(w / 2.0)):
                    pts = q[:-2] + [end]
                    pts = pts[::-1] if at_start else pts
                    out[i] = (n, l, pts, w)
                    break
    return out


def _seg_cells(pts_mm):
    """Sample (gx, gy) cells along a polyline for connectivity seeding."""
    out = []
    for (x0, y0), (x1, y1) in zip(pts_mm, pts_mm[1:]):
        n = max(1, int(math.ceil(math.hypot(x1 - x0, y1 - y0) / (GRID * 2))))
        for i in range(n + 1):
            t = i / n
            out.append((gx(x0 + (x1 - x0) * t), gy(y0 + (y1 - y0) * t)))
    return out


class FastRouter:
    def __init__(self, route_mod=None):
        if route_mod is not None:
            bind_route(route_mod)
        elif route is None:
            import importlib
            bind_route(importlib.import_module('route'))
        self.lib = _load_lib()
        self.r = self.lib.router_create(W, H, NL)
        self.buf_cap = 20000
        self.out_buf = (ctypes.c_int32 * (3 * self.buf_cap))()
        self.pads = route.pads
        self.net_names = route.net_names
        self.NID = route.NID
        # net_val in C is nid + 1 (0 is free)
        self.pad_layers = {}
        for p in self.pads:
            if p.drill > 0:
                self.pad_layers[id(p)] = (0, 1, 2)
            elif p.drill < 0:
                self.pad_layers[id(p)] = (1,)
            else:
                self.pad_layers[id(p)] = (0,)

        # Track clearance radii in grid cells (conservative ceil so KiCad DRC >= CLR + margin)
        self.trk_clr_mm = TRACK_W / 2.0 + CLR + 0.015       # 0.165 mm -> 4 cells (0.20 mm) -> super clean!
        self.via_clr_mm = VIA_D / 2.0 + CLR + 0.015         # 0.340 mm -> 7 cells (0.35 mm)
        self.trk_rad = int(math.ceil((TRACK_W + CLR + 0.015) / GRID))  # center-to-center track-track = 0.215 -> 5? Wait:
        # Let's compute exact center-to-center radii carefully:
        # Track (0.10) to Track (0.10) min center-to-center = 0.10 + 0.10 = 0.20 mm -> 4 cells (0.20 mm)
        # Track (0.10) to Via (0.45) min center-to-center = 0.05 + 0.225 + 0.10 = 0.375 mm -> 8 cells (0.40 mm)
        # Via (0.45) to Via (0.45) min center-to-center = 0.45 + 0.10 = 0.55 mm -> 11 cells (0.55 mm)
        self.tt_rad = int(math.ceil((TRACK_W + CLR + 0.005) / GRID))          # 5 cells = 0.25? Wait: (0.1+0.1+0.005)/0.05 = 4.1 -> 5; let's use exact 0.205 -> 4.1 -> 5 or 0.20 -> 4
        # Wait: on 0.35 mm QFN pitch (7 cells), if tt_rad=4 (0.20 mm), two parallel tracks 5 cells (0.25 mm) apart have 0.15 mm gap!
        # Let's check: at dist 4 cells (0.20 mm), edge gap = 0.20 - 0.10 = 0.10 mm (exact DRC limit). At 5 cells (0.25 mm), gap = 0.15 mm!
        # On 0.05 mm grid, a disc of radius 4 blocks dist <= 4 (0.20 mm), so nearest unblocked cell is dist 5 (0.25 mm) -> 0.15 mm gap,
        # OR dist sqrt(17)=4.12 (0.206 mm) -> 0.106 mm gap! That guarantees >= 0.106 mm clearance EVERYWHERE!
        self.hole_clr = float(getattr(D, 'KICAD_RULES', {}).get('min_hole_clearance', 0.20))
        self.hole_h2h = float(getattr(D, 'KICAD_RULES', {}).get('min_hole_to_hole', 0.25))
        self.via_keep_mm = max(VIA_D / 2.0 + CLR, VIA_DRILL / 2.0 + self.hole_clr)
        # cells at most tt_rad apart are blocked, so the nearest free one is sqrt(tt_rad^2 + 1) away: 4 for 0.10 + 0.10 mm
        self.tt_rad = max(1, math.ceil(math.sqrt(max(0.0, ((TRACK_W + CLR) / GRID) ** 2 - 1)) - 1e-6))
        self.tv_rad = int(math.ceil((TRACK_W / 2.0 + self.via_keep_mm) / GRID))
        self.vv_rad = int(math.ceil(max(VIA_D + CLR, VIA_DRILL + self.hole_h2h, (VIA_D + VIA_DRILL) / 2.0 + self.hole_clr) / GRID - 1e-6))

        self.routed_tracks = collections.defaultdict(list)  # nid -> [(L, pts_mm, w)]
        self.routed_vias = collections.defaultdict(list)    # nid -> [(x_mm, y_mm)]
        _in1_step = int(getattr(D, 'IN1_STEP_PENALTY', 1))
        _in1_via = int(getattr(D, 'IN1_VIA_PENALTY', 0))
        if _in1_step != 1 or _in1_via != 0:
            self.lib.router_set_layer_cost(self.r, 2, _in1_step, _in1_via)
        self._build_static()

    def _stamp_mask(self, xs, ys, layers, val, is_via=False):
        if len(xs) == 0:
            return
        # Direct ctypes pointer access to stat_trk / stat_via for fast bulk polygon stamping
        # Router struct layout: W, H, nL, HW, N (5 ints = 20 bytes + 4 pad = 24 bytes on arm64), then pointers
        # Easier & 100% ABI-safe: stamp horizontal runs with router_stamp_stat_box!
        order = np.lexsort((xs, ys))
        xs, ys = xs[order], ys[order]
        # Group consecutive x in same y
        n = len(xs)
        i = 0
        while i < n:
            y = int(ys[i])
            x0 = int(xs[i])
            j = i + 1
            while j < n and ys[j] == y and xs[j] == xs[j - 1] + 1:
                j += 1
            x1 = int(xs[j - 1])
            if is_via:
                self.lib.router_stamp_stat_box(self.r, 0, x0, y, x1, y, val, 1)
            else:
                for L in layers:
                    self.lib.router_stamp_stat_box(self.r, L, x0, y, x1, y, val, 0)
            i = j

    def _build_static(self):
        t0 = time.time()
        # 1. Board outline + cutouts (keep tracks 0.32 mm and vias 0.55 mm from edges)
        outline = getattr(D, 'BOARD_OUTLINE', None)
        if outline:
            board_poly = Polygon(outline)
            # Mark outside of board inset by 0.32 mm as WALL
            outer = Polygon([(0, 0), (BOARD_W, 0), (BOARD_W, BOARD_H), (0, BOARD_H)])
            wall_trk = outer.difference(board_poly.buffer(-0.40, join_style=2))
            wall_via = outer.difference(board_poly.buffer(-0.55, join_style=2))
            for g in (list(wall_trk.geoms) if hasattr(wall_trk, 'geoms') else [wall_trk]):
                xs, ys = _rasterize_poly(g)
                self._stamp_mask(xs, ys, (0, 1, 2), WALL, is_via=False)
            for g in (list(wall_via.geoms) if hasattr(wall_via, 'geoms') else [wall_via]):
                xs, ys = _rasterize_poly(g)
                self._stamp_mask(xs, ys, (0,), WALL, is_via=True)
        for cut in getattr(D, 'BOARD_CUTOUTS', []):
            xs, ys = _rasterize_poly(cut, 0.40)
            self._stamp_mask(xs, ys, (0, 1, 2), WALL, is_via=False)
            xs, ys = _rasterize_poly(cut, 0.55)
            self._stamp_mask(xs, ys, (0,), WALL, is_via=True)

        # 2. NPTH holes (output.py checks d/2 + 0.30 mm clearance from copper)
        for hx, hy, hd in getattr(D, 'HOLES', []):
            r_trk = int(math.ceil((hd / 2.0 + 0.32 + TRACK_W / 2.0) / GRID))
            r_via = int(math.ceil((hd / 2.0 + 0.32 + VIA_D / 2.0) / GRID))
            for L in (0, 1, 2):
                self.lib.router_stamp_stat_disc(self.r, L, gx(hx), gy(hy), r_trk, WALL, 0)
            self.lib.router_stamp_stat_disc(self.r, 0, gx(hx), gy(hy), r_via, WALL, 1)
            r_hole = int(math.ceil((hd / 2.0 + VIA_DRILL / 2.0 + 0.28) / GRID))
            self.lib.router_stamp_stat_hole(self.r, gx(hx), gy(hy), r_hole, WALL)

        # 3. KEEPOUTS (all layers) and LAYER_KEEPOUTS
        for ko in getattr(D, 'KEEPOUTS', []):
            xs, ys = _rasterize_poly(ko, TRACK_W / 2.0 + CLR)
            self._stamp_mask(xs, ys, (0, 1, 2), WALL, is_via=False)
            xs, ys = _rasterize_poly(ko, VIA_D / 2.0 + CLR)
            self._stamp_mask(xs, ys, (0,), WALL, is_via=True)
        for lay, ko in getattr(D, 'LAYER_KEEPOUTS', []):
            if lay not in LNAME_TO_IDX:
                continue
            L = LNAME_TO_IDX[lay]
            xs, ys = _rasterize_poly(ko, TRACK_W / 2.0 + CLR)
            self._stamp_mask(xs, ys, (L,), WALL, is_via=False)
            # Only block vias where ALL 3 routing layers are kept out (e.g. GAP_BAND), not In1-only keepouts
        _ko_by_poly = collections.defaultdict(set)
        for lay, ko in getattr(D, 'LAYER_KEEPOUTS', []):
            if lay in LNAME_TO_IDX:
                _ko_by_poly[tuple(ko)].add(LNAME_TO_IDX[lay])
        for ko, lays in _ko_by_poly.items():
            if len(lays) == NL:
                xs, ys = _rasterize_poly(ko, VIA_D / 2.0 + CLR)
                self._stamp_mask(xs, ys, (0,), WALL, is_via=True)
        _gnd_nval = (self.NID['GND'] + 1) if 'GND' in self.NID else WALL
        for ko in getattr(D, 'VIA_KEEPOUTS', []):
            xs, ys = _rasterize_poly(ko, 0.0)
            self._stamp_mask(xs, ys, (0,), _gnd_nval, is_via=True)

        # 4. Pads: stamp clearance halos first, then ensure each pad's own center cell is owned by its net
        pad_trk_pad = TRACK_W / 2.0 + CLR          # 0.150 mm (exact DRC clearance)
        pad_via_pad = self.via_keep_mm             # max(VIA_D/2 + CLR, VIA_DRILL/2 + min_hole_clearance)
        for p in self.pads:
            nval = (self.NID[p.net] + 1) if p.net else WALL
            lays = self.pad_layers[id(p)]
            if p.drill > 0:
                r_hole = int(math.ceil((p.drill / 2.0 + VIA_DRILL / 2.0 + 0.28) / GRID))
                self.lib.router_stamp_stat_hole(self.r, gx(p.x), gy(p.y), r_hole, nval)
            if p.shape == 'circle':
                r_base = p.w / 2.0 + pad_trk_pad
                if p.drill > 0:
                    r_base = max(r_base, p.drill / 2.0 + 0.20 + TRACK_W / 2.0 + 0.02)
                rt = int(math.ceil(r_base / GRID))
                rv = int(math.ceil((p.w / 2.0 + pad_via_pad) / GRID))
                for L in lays:
                    self.lib.router_stamp_stat_disc(self.r, L, gx(p.x), gy(p.y), rt, nval, 0)
                self.lib.router_stamp_stat_disc(self.r, 0, gx(p.x), gy(p.y), rv, nval, 1)
            else:
                x0, x1 = gx(p.x - p.w / 2.0 - pad_trk_pad), gx(p.x + p.w / 2.0 + pad_trk_pad)
                y0, y1 = gy(p.y - p.h / 2.0 - pad_trk_pad), gy(p.y + p.h / 2.0 + pad_trk_pad)
                for L in lays:
                    self.lib.router_stamp_stat_box(self.r, L, x0, y0, x1, y1, nval, 0)
                vx0, vx1 = gx(p.x - p.w / 2.0 - pad_via_pad), gx(p.x + p.w / 2.0 + pad_via_pad)
                vy0, vy1 = gy(p.y - p.h / 2.0 - pad_via_pad), gy(p.y + p.h / 2.0 + pad_via_pad)
                self.lib.router_stamp_stat_box(self.r, 0, vx0, vy0, vx1, vy1, nval, 1)

        # 5. PREWIRE fixed tracks and vias
        _diff_nets = {n for pr in getattr(D, 'PAIRS', ()) for n in pr}
        for t in PREWIRE['tracks']:
            n, L, pts = t[:3]
            tw = t[3] if len(t) > 3 else route.width(n)
            if L not in (0, 1, 2):
                continue
            nval = self.NID[n] + 1
            rt = int(math.ceil((tw / 2.0 + TRACK_W / 2.0 + CLR + 0.01) / GRID))
            rv = int(math.ceil((tw / 2.0 + self.via_keep_mm + 0.015) / GRID))
            # Protect In1.Cu GND reference continuity under F.Cu differential pairs and SDMMC:
            # default >= (VIA_D/2 + zone_clr 0.30 + 0.05 = 0.60 mm), or D.REF_VIA (e.g. 0.85 mm for 3h ±0.30 mm).
            _ref_via_mm = float(getattr(D, 'REF_VIA', VIA_D / 2.0 + 0.30 + 0.05))
            rv_ref = int(math.ceil(_ref_via_mm / GRID)) if (L == 0 and (n in _diff_nets or n.startswith('SD_'))) else 0
            for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
                self.lib.router_stamp_stat_seg(self.r, L, gx(x0), gy(y0), gx(x1), gy(y1), rt, nval, 0)
                self.lib.router_stamp_stat_seg(self.r, 0, gx(x0), gy(y0), gx(x1), gy(y1), rv, nval, 1)
                if rv_ref:
                    self.lib.router_stamp_stat_seg(self.r, 0, gx(x0), gy(y0), gx(x1), gy(y1), rv_ref, _gnd_nval, 1)
        for n, vx, vy in PREWIRE['vias']:
            nval = self.NID[n] + 1
            for L in (0, 1, 2):
                self.lib.router_stamp_stat_disc(self.r, L, gx(vx), gy(vy), self.tv_rad + 1, nval, 0)
            self.lib.router_stamp_stat_disc(self.r, 0, gx(vx), gy(vy), self.vv_rad + 1, nval, 1)
            self.lib.router_stamp_stat_hole(self.r, gx(vx), gy(vy), self.vv_rad, nval)

        # 6. Guarantee every pad's own copper interior and every PREWIRE via center is passable for its own net,
        # AND forbid via-in-SMD-pad (stamp WALL on stat_via over every SMD pad not in VIA_IN_PAD_OK)
        for p in self.pads:
            if not p.net:
                continue
            nval = self.NID[p.net] + 1
            x0, x1 = gx(p.x - p.w / 2.0), gx(p.x + p.w / 2.0)
            y0, y1 = gy(p.y - p.h / 2.0), gy(p.y + p.h / 2.0)
            for L in self.pad_layers[id(p)]:
                self.lib.router_force_stat_box(self.r, L, x0, y0, x1, y1, nval)
            if p.drill <= 0 and not getattr(D, 'VIA_IN_PAD', False):
                # Keep routed via annular ring >= 0.10 mm clear of SMD pad copper (matches output.py DRC);
                # VIA_IN_PAD_OK EP vias are re-stamped right below so no new via can clip the edge of an EP pad.
                m = VIA_D / 2.0 + 0.10
                self.lib.router_stamp_stat_box(self.r, 0, gx(p.x - p.w / 2.0 - m), gy(p.y - p.h / 2.0 - m),
                                               gx(p.x + p.w / 2.0 + m), gy(p.y + p.h / 2.0 + m), WALL, 1)
        for n, vx, vy in PREWIRE['vias']:
            nval = self.NID[n] + 1
            cx, cy = gx(vx), gy(vy)
            for L in (0, 1, 2):
                self.lib.router_force_stat_box(self.r, L, cx - 1, cy - 1, cx + 1, cy + 1, nval)
        print(f'Static obstacle map ({W}x{H}x{NL} @ {GRID} mm) built in {time.time() - t0:.2f}s')

    def _stamp_net(self, nid, delta):
        nval = nid + 1
        for L, pts, w in self.routed_tracks[nid]:
            rt = int(math.ceil((w / 2.0 + TRACK_W / 2.0 + CLR + (0.03 if w > TRACK_W else 0.0)) / GRID))
            rv = int(math.ceil((w / 2.0 + self.via_keep_mm) / GRID))
            for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
                self.lib.router_dyn_seg(self.r, L, gx(x0), gy(y0), gx(x1), gy(y1), rt, rv, nval, delta)
        for vx, vy in self.routed_vias[nid]:
            self.lib.router_dyn_via(self.r, gx(vx), gy(vy), self.tv_rad, self.vv_rad, nval, delta)

    def _snap_endpoint(self, nid, L, pt):
        """Return exact pad/via contact point if within 0.05 mm of a pad's copper or via centre, else None.
        Callers prepend/append a tiny stub inside the pad rather than tilting the A* segment."""
        name = self.net_names[nid]
        x, y = pt
        best_d, best_p = 0.05, None
        for p in self.pads:
            if p.net == name and L in self.pad_layers[id(p)]:
                if p.shape == 'circle':
                    d = math.hypot(p.x - x, p.y - y)
                    cand = (round(p.x, 4), round(p.y, 4))
                else:
                    # Clamp to pad interior (inset 0.01 mm) so even off-center edges of long QFN pads connect cleanly
                    hx, hy = max(0.0, p.w / 2.0 - 0.01), max(0.0, p.h / 2.0 - 0.01)
                    cx = min(max(x, p.x - hx), p.x + hx)
                    cy = min(max(y, p.y - hy), p.y + hy)
                    d = math.hypot(cx - x, cy - y)
                    cand = (round(cx, 4), round(cy, 4))
                if 1e-4 < d <= best_d:
                    best_d, best_p = d, cand
        for n, vx, vy in PREWIRE['vias']:
            if n == name:
                d = math.hypot(vx - x, vy - y)
                if 1e-4 < d <= best_d:
                    best_d, best_p = d, (round(vx, 4), round(vy, 4))
        for vx, vy in self.routed_vias[nid]:
            d = math.hypot(vx - x, vy - y)
            if 1e-4 < d <= best_d:
                best_d, best_p = d, (round(vx, 4), round(vy, 4))
        # Also snap T-junctions onto off-grid PREWIRE tracks and same-net dynamic tracks
        for t in PREWIRE['tracks']:
            if t[0] == name and t[1] == L and len(t[2]) >= 2:
                ls = LineString(t[2])
                pt_o = Point(x, y)
                d = ls.distance(pt_o)
                if 1e-4 < d <= best_d:
                    proj = ls.interpolate(ls.project(pt_o))
                    best_d, best_p = d, (round(proj.x, 4), round(proj.y, 4))
        for tL, tpts, _ in self.routed_tracks[nid]:
            if tL == L and len(tpts) >= 2:
                ls = LineString(tpts)
                pt_o = Point(x, y)
                d = ls.distance(pt_o)
                if 1e-4 < d <= best_d:
                    proj = ls.interpolate(ls.project(pt_o))
                    best_d, best_p = d, (round(proj.x, 4), round(proj.y, 4))
        return best_p

    def _record_track(self, nid, run_L, pts, w, rt, rv):
        """Append a routed polyline and immediately register all its segments in the C dynamic grid.

        Unifying normal segments and immediate-via off-grid endpoint snap stubs through one path
        guarantees exact +1/-1 ref-count symmetry during `_stamp_net(nid, -1)` and `_rip_intersecting`
        (preventing the sub-grid rollback underflow where foreign copper vanished from `router_via_free`).
        """
        if len(pts) < 2:
            return
        nval = nid + 1
        self.routed_tracks[nid].append((run_L, pts, w))
        for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
            self.lib.router_dyn_seg(self.r, run_L, gx(x0), gy(y0), gx(x1), gy(y1), rt, rv, nval, +1)

    def _add_path(self, nid, path_triples, w):
        """Convert C A* output [(L, gx, gy), ...] into tracks + vias, stamp them dynamically."""
        if len(path_triples) < 2:
            return
        nval = nid + 1
        rt = int(math.ceil((w / 2.0 + TRACK_W / 2.0 + CLR + (0.03 if w > TRACK_W else 0.0)) / GRID))
        rv = int(math.ceil((w / 2.0 + self.via_keep_mm) / GRID))
        run_L = path_triples[0][0]
        run_pts = [(path_triples[0][1], path_triples[0][2])]
        first_seg = True
        for idx_p, (L, x, y) in enumerate(path_triples[1:], 1):
            if L != run_L:
                if len(run_pts) >= 2:
                    simp = _simplify_grid_path(run_pts)
                    if first_seg:
                        sp = self._snap_endpoint(nid, run_L, simp[0])
                        if sp is not None:
                            simp = [sp] + simp
                        first_seg = False
                    self._record_track(nid, run_L, simp, w, rt, rv)
                elif first_seg:
                    # Path starts with an immediate via on a pad; add tiny stub if pad centre is off-grid
                    p0 = (mm(run_pts[0][0]), mm(run_pts[0][1]))
                    sp = self._snap_endpoint(nid, run_L, p0)
                    if sp is not None:
                        self._record_track(nid, run_L, [sp, p0], w, rt, rv)
                    first_seg = False
                vx, vy = mm(x), mm(y)
                # Reuse existing same-net via if A* transitions at an existing via center (prevents holes_co_located)
                existing_v = (any(math.hypot(vx - ox, vy - oy) < 0.08 for ox, oy in self.routed_vias[nid]) or
                              any(nn == self.net_names[nid] and math.hypot(vx - ox, vy - oy) < 0.08 for nn, ox, oy in PREWIRE['vias']))
                if not existing_v:
                    self.routed_vias[nid].append((vx, vy))
                    self.lib.router_dyn_via(self.r, x, y, self.tv_rad, self.vv_rad, nval, +1)
                run_L = L
                run_pts = [(x, y)]
            else:
                run_pts.append((x, y))
        if len(run_pts) >= 2:
            simp = _simplify_grid_path(run_pts)
            if first_seg:
                sp = self._snap_endpoint(nid, run_L, simp[0])
                if sp is not None:
                    simp = [sp] + simp
            ep = self._snap_endpoint(nid, run_L, simp[-1])
            if ep is not None:
                simp = simp + [ep]
            self._record_track(nid, run_L, simp, w, rt, rv)
        elif len(run_pts) == 1:
            p1 = (mm(run_pts[0][0]), mm(run_pts[0][1]))
            ep = self._snap_endpoint(nid, run_L, p1)
            if ep is not None:
                self._record_track(nid, run_L, [p1, ep], w, rt, rv)

    def _run_astar(self, nid, srcs, tgts, strict=1, rip_cost=260, via_cost=380, turn_cost=4, max_iter=800000, extra_rad=0):
        s_arr = (ctypes.c_int32 * (3 * len(srcs)))()
        for i, (L, x, y) in enumerate(srcs):
            s_arr[3 * i], s_arr[3 * i + 1], s_arr[3 * i + 2] = L, x, y
        t_arr = (ctypes.c_int32 * (3 * len(tgts)))()
        for i, (L, x, y) in enumerate(tgts):
            t_arr[3 * i], t_arr[3 * i + 1], t_arr[3 * i + 2] = L, x, y
        n = self.lib.router_astar(self.r, nid + 1, s_arr, len(srcs), t_arr, len(tgts),
                                  strict, rip_cost, via_cost, turn_cost, max_iter, extra_rad,
                                  self.out_buf, self.buf_cap)
        if n <= 0:
            return None
        return [(self.out_buf[3 * i], self.out_buf[3 * i + 1], self.out_buf[3 * i + 2]) for i in range(n)]

    def _net_components(self, nid):
        """Return list of connected components for net `nid`, each a list of (L, gx, gy) seed cells."""
        name = self.net_names[nid]
        net_pads = [p for p in self.pads if p.net == name]
        pre_tr = [t for t in PREWIRE['tracks'] if t[0] == name]
        pre_vi = [(x, y) for n, x, y in PREWIRE['vias'] if n == name]
        dyn_tr = self.routed_tracks[nid]
        dyn_vi = self.routed_vias[nid]

        # Build union-find over pads + prewire tracks + prewire vias + dyn tracks + dyn vias
        items = []  # (kind, layers, geom, seeds)
        for p in self.pads:
            if p.net != name:
                continue
            lays = self.pad_layers[id(p)]
            # Exact pad copper geometry (never inflate rectangular fine-pitch pads into overlapping circles!)
            g = (Point(p.x, p.y).buffer(p.w / 2.0) if p.shape == 'circle'
                 else sbox(p.x - p.w / 2.0, p.y - p.h / 2.0, p.x + p.w / 2.0, p.y + p.h / 2.0))
            seeds = [(L, gx(p.x), gy(p.y)) for L in lays]
            items.append((lays, g, seeds))
        for t in pre_tr:
            L, pts = t[1], t[2]
            tw = t[3] if len(t) > 3 else route.width(name)
            if L not in (0, 1, 2):
                continue
            g = LineString(pts).buffer(max(0.02, tw / 2.0 - 0.005))
            seeds = [(L, x, y) for x, y in _seg_cells(pts)]
            items.append(((L,), g, seeds))
        for vx, vy in pre_vi:
            g = Point(vx, vy).buffer(VIA_D / 2.0 - 0.005)
            items.append(((0, 1, 2), g, [(L, gx(vx), gy(vy)) for L in (0, 1, 2)]))
        for L, pts, tw in dyn_tr:
            g = LineString(pts).buffer(0.012)
            seeds = [(L, x, y) for x, y in _seg_cells(pts)]
            items.append(((L,), g, seeds))
        for vx, vy in dyn_vi:
            g = Point(vx, vy).buffer(VIA_D / 2.0 - 0.005)
            items.append(((0, 1, 2), g, [(L, gx(vx), gy(vy)) for L in (0, 1, 2)]))

        n = len(items)
        parent = list(range(n))

        def find(i):
            while parent[i] != i:
                parent[i] = parent[parent[i]]
                i = parent[i]
            return i

        for i in range(n):
            li, gi, _ = items[i]
            for j in range(i + 1, n):
                if find(i) == find(j):
                    continue
                lj, gj, _ = items[j]
                if (set(li) & set(lj)) and gi.intersects(gj):
                    parent[find(i)] = find(j)

        comps = collections.defaultdict(list)
        for i, (_, _, seeds) in enumerate(items):
            comps[find(i)].extend(seeds)
        # Deduplicate seeds per component
        return [list(dict.fromkeys(v)) for v in comps.values()]

    def route_net(self, nid, max_iter=800000, strict=1, rip_cost=150):
        """Route all disconnected components of net `nid`, continuing past blocked edges so multi-pad nets
        connect as many pads as possible instead of aborting on the first blocked pad."""
        name = self.net_names[nid]
        w_nom = route.width(name)
        extra_rad = max(0, int(math.ceil((w_nom - TRACK_W) / (2.0 * GRID))))
        comps = self._net_components(nid)
        blocked_seeds = set()
        _guard = 0
        while len(comps) > 1 and _guard < 120:
            _guard += 1
            # Rank all component pairs by distance, skipping pairs whose endpoints already failed
            pairs = []
            for i in range(len(comps)):
                si = comps[i][::max(1, len(comps[i]) // 8)]
                for j in range(i + 1, len(comps)):
                    if (comps[i][0], comps[j][0]) in blocked_seeds:
                        continue
                    sj = comps[j][::max(1, len(comps[j]) // 8)]
                    d = min((a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2 for a in si for b in sj)
                    pairs.append((d, i, j))
            if not pairs:
                return False
            pairs.sort()
            # Pick diverse component pairs (at most 1 closest unblocked edge per component, up to 20 tries)
            # so a single locally-blocked cluster on a 40-pad net (V3V3) doesn't starve the other 34 pads.
            cand = []
            used_c = set()
            for d, i, j in pairs:
                if i not in used_c or j not in used_c:
                    cand.append((d, i, j))
                    used_c.add(i)
                    used_c.add(j)
                    if len(cand) >= 10:
                        break
            routed_one = False
            for _, bi, bj in cand:
                w = w_nom
                path = self._run_astar(nid, comps[bi], comps[bj], strict=strict, rip_cost=rip_cost,
                                       max_iter=max_iter, extra_rad=extra_rad)
                if path is None and extra_rad > 0:
                    path = self._run_astar(nid, comps[bi], comps[bj], strict=strict, rip_cost=rip_cost,
                                           max_iter=max_iter, extra_rad=0)
                    if path is not None:
                        w = TRACK_W
                if path is not None:
                    self._add_path(nid, path, w)
                    new_comps = self._net_components(nid)
                    if len(new_comps) < len(comps):
                        comps = new_comps
                        blocked_seeds.clear()
                        routed_one = True
                        break
                blocked_seeds.add((comps[bi][0], comps[bj][0]))
            if not routed_one:
                return False
        return len(comps) <= 1

    def _conflicting_nets(self, nid):
        """Return set of other dynamic net IDs whose copper conflicts with nid's dynamic copper."""
        my_trks = self.routed_tracks.get(nid, ())
        my_vias = self.routed_vias.get(nid, ())
        if not my_trks and not my_vias:
            return set()
        by_L = collections.defaultdict(list)
        for L, pts, w in my_trks:
            by_L[L].append(LineString(pts).buffer(w / 2.0 + TRACK_W / 2.0 + CLR))
        for vx, vy in my_vias:
            g = Point(vx, vy).buffer(VIA_D / 2.0 + TRACK_W / 2.0 + CLR)
            for L in (0, 1, 2):
                by_L[L].append(g)
        from shapely.ops import unary_union
        u_L = {L: unary_union(gs) for L, gs in by_L.items()}
        u_v = unary_union([Point(vx, vy).buffer(VIA_D + CLR) for vx, vy in my_vias]) if my_vias else None
        out = set()
        for other, trks in self.routed_tracks.items():
            if other == nid or not trks:
                continue
            hit = False
            for L, pts, _ in trks:
                u = u_L.get(L)
                if u is not None and LineString(pts).intersects(u):
                    hit = True
                    break
            if not hit and u_v is not None:
                for vx, vy in self.routed_vias.get(other, ()):
                    if u_v.contains(Point(vx, vy)):
                        hit = True
                        break
            if hit:
                out.add(other)
        return out

    def _find_blockers(self, nid):
        """Run a mincut soft-cost A* probe and return the set of dynamic net IDs crossed."""
        comps = self._net_components(nid)
        if len(comps) <= 1:
            return set(), None, None, None
        pairs = []
        for i in range(len(comps)):
            si = comps[i][::max(1, len(comps[i]) // 8)]
            for j in range(i + 1, len(comps)):
                sj = comps[j][::max(1, len(comps[j]) // 8)]
                d = min((a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2 for a in si for b in sj)
                pairs.append((d, i, j))
        pairs.sort()
        path = None
        for _, bi, bj in pairs[:2]:
            path = self._run_astar(nid, comps[bi], comps[bj], strict=0, rip_cost=260, via_cost=300,
                                   max_iter=500000, extra_rad=0)
            if path is None:
                path = self._run_astar(nid, comps[bi], comps[bj], strict=0, rip_cost=100, via_cost=200,
                                       max_iter=600000, extra_rad=0)
            if path is None:
                path = self._run_astar(nid, comps[bi], comps[bj], strict=0, rip_cost=30, via_cost=150,
                                       max_iter=900000, extra_rad=0)
            if path is not None:
                break
        if path is None:
            return set(), None, None, None
        # Find which dynamic routed nets intersect this probe path
        probe_ls = {}
        for L, x, y in path:
            probe_ls.setdefault(L, []).append((mm(x), mm(y)))
        _w_net = max(TRACK_W, route.width(self.net_names[nid]))
        _pg_buf = _w_net + CLR + 0.10
        _via_buf = max(VIA_D + CLR, VIA_DRILL + self.hole_h2h) + 0.05
        probe_geoms = {L: LineString(pts).buffer(_pg_buf) if len(pts) > 1 else Point(pts[0]).buffer(_pg_buf)
                       for L, pts in probe_ls.items()}
        probe_all = LineString([(mm(x), mm(y)) for _, x, y in path]).buffer(_via_buf) if len(path) > 1 else Point(mm(path[0][1]), mm(path[0][2])).buffer(_via_buf)
        blockers = set()
        for other_nid, trks in self.routed_tracks.items():
            # Never treat PLANES nets (e.g. pre-tapped GND/AGND stubs) as rip-up blockers:
            # ripping a plane net and passing it to ordinary route_net() attempts to web-route
            # hundreds of unconnected plane pads across signal layers before zone fill.
            if other_nid == nid or self.net_names[other_nid] in PLANES:
                continue
            hit = False
            for L, pts, w in trks:
                pg = probe_geoms.get(L)
                if pg is not None and LineString(pts).intersects(pg):
                    hit = True
                    break
            if not hit:
                for vx, vy in self.routed_vias.get(other_nid, ()):
                    if probe_all.contains(Point(vx, vy)):
                        hit = True
                        break
            if hit:
                blockers.add(other_nid)
        return blockers, path, probe_geoms, probe_all

    def _rip_intersecting(self, nid, probe_geoms, probe_all):
        """Rip only the tracks/vias of `nid` that intersect the probe (or whole net if <= 4 tracks).
        Preserves intact segments of large buses like V3V3/V5/SYS/I2C instead of re-routing 79 pads!"""
        trks = self.routed_tracks[nid]
        vis = self.routed_vias[nid]
        if len(trks) <= 4:
            self._stamp_net(nid, -1)
            trks.clear()
            vis.clear()
            return
        nval = nid + 1
        keep_tr, rip_tr = [], []
        for t in trks:
            L, pts, w = t
            pg = probe_geoms.get(L)
            if pg is not None and LineString(pts).intersects(pg):
                rip_tr.append(t)
            else:
                keep_tr.append(t)
        keep_vi, rip_vi = [], []
        for vx, vy in vis:
            if probe_all.contains(Point(vx, vy)):
                rip_vi.append((vx, vy))
            else:
                keep_vi.append((vx, vy))
        for L, pts, w in rip_tr:
            rt = int(math.ceil((w / 2.0 + TRACK_W / 2.0 + CLR + (0.03 if w > TRACK_W else 0.0)) / GRID))
            rv = int(math.ceil((w / 2.0 + self.via_keep_mm) / GRID))
            for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
                self.lib.router_dyn_seg(self.r, L, gx(x0), gy(y0), gx(x1), gy(y1), rt, rv, nval, -1)
        for vx, vy in rip_vi:
            self.lib.router_dyn_via(self.r, gx(vx), gy(vy), self.tv_rad, self.vv_rad, nval, -1)
        self.routed_tracks[nid] = keep_tr
        self.routed_vias[nid] = keep_vi

    def route_plane_taps(self):
        """Connect SMD pads of PLANES nets (GND, AGND) directly to In2.Cu with short fanout stubs + vias."""
        t0 = time.time()
        # Temporarily relax In1.Cu step/via penalty during plane tapping so out-of-plane
        # return paths (e.g. remote AGND mics) and Pass-2 blocker re-routes can close cleanly.
        in1_step = int(getattr(D, 'IN1_STEP_PENALTY', 1))
        in1_via = int(getattr(D, 'IN1_VIA_PENALTY', 0))
        if in1_step != 1 or in1_via != 0:
            self.lib.router_set_layer_cost(self.r, 2, 1, 0)
        try:
            return self._route_plane_taps_inner(t0)
        finally:
            if in1_step != 1 or in1_via != 0:
                self.lib.router_set_layer_cost(self.r, 2, in1_step, in1_via)

    def _route_plane_taps_inner(self, t0):
        plane_polys = {}
        for n in PLANES:
            sh = PLANE_SHAPES.get(n)
            if sh:
                p = Polygon(sh[0], sh[1]).buffer(-0.35, join_style=2)
            else:
                p = Polygon(getattr(D, 'BOARD_OUTLINE', [(0, 0), (BOARD_W, 0), (BOARD_W, BOARD_H), (0, BOARD_H)])).buffer(-0.35)
            plane_polys[n] = p

        tapped, failed = 0, []
        for n in sorted(PLANES, key=lambda k: plane_polys[k].area):
            if n not in self.NID:
                continue
            nid = self.NID[n]
            nval = nid + 1
            poly = plane_polys[n]
            # Existing vias & tracks of this plane net (prewire + pre-taps)
            pre_vias = [(x, y) for nn, x, y in PREWIRE['vias'] if nn == n] + list(self.routed_vias[nid])
            pre_tr = [LineString(t[2]).buffer(0.1) for t in PREWIRE['tracks'] if t[0] == n] + [
                LineString(pts).buffer(0.1) for _, pts, _ in self.routed_tracks[nid] if len(pts) >= 2]
            # Collect SMD pads AND any PTH pads outside this net's plane polygon (in-plane pads first, out-of-plane second)
            target_pads = [p for p in self.pads if p.net == n and (p.drill <= 0 or not poly.contains(Point(p.x, p.y)))]
            target_pads.sort(key=lambda p: (0 if poly.contains(Point(p.x, p.y)) else 1, p.x, p.y))
            for p in target_pads:
                lays = self.pad_layers[id(p)]
                L = lays[0]
                pt = Point(p.x, p.y)
                if any(pt.distance(Point(vx, vy)) < max(p.w, p.h) / 2.0 + VIA_D / 2.0 for vx, vy in pre_vias):
                    continue
                if any(g.intersects(pt.buffer(max(p.w, p.h) / 2.0 + 0.05)) for g in pre_tr):
                    continue
                px, py = gx(p.x), gy(p.y)
                srcs = [(sl, px, py) for sl in lays]
                found = None
                if poly.contains(pt):
                    # Try placing a via in a spiral around (p.x, p.y) within 4.5 mm inside the plane polygon
                    for rad in range(0, int(4.5 / GRID), 2):
                        steps = max(1, int(2 * math.pi * rad / 2))
                        for k in range(steps):
                            a = 2 * math.pi * k / steps
                            vx = px + int(round(rad * math.cos(a)))
                            vy = py + int(round(rad * math.sin(a)))
                            if not self.lib.router_via_free(self.r, vx, vy, nval):
                                continue
                            if not poly.contains(Point(mm(vx), mm(vy))):
                                continue
                            path = self._run_astar(nid, [(L, px, py)], [(L, vx, vy)], strict=1, via_cost=5000, max_iter=15000)
                            if path is not None:
                                found = (vx, vy, path)
                                break
                        if found:
                            break
                if found:
                    vx, vy, path = found
                    self._add_path(nid, path, TRACK_W)
                    self.routed_vias[nid].append((mm(vx), mm(vy)))
                    self.lib.router_dyn_via(self.r, vx, vy, self.tv_rad, self.vv_rad, nval, +1)
                    tapped += 1
                else:
                    # Fallback 1: route strictly to nearest plane-connected via or routed track of this plane net
                    vias_now = [(vx, vy) for vx, vy in (pre_vias + self.routed_vias[nid]) if poly.contains(Point(vx, vy))]
                    if vias_now:
                        vias_now.sort(key=lambda q: (q[0] - p.x) ** 2 + (q[1] - p.y) ** 2)
                        tgts = [(tl, gx(vx), gy(vy)) for vx, vy in vias_now[:24] for tl in (0, 1, 2)]
                        for tL, tpts, _ in self.routed_tracks[nid]:
                            for tx, ty in tpts[::max(1, len(tpts) // 4)]:
                                if math.hypot(tx - p.x, ty - p.y) < 12.0:
                                    tgts.append((tL, gx(tx), gy(ty)))
                        m_it = 250000 if poly.contains(pt) else 4000000
                        path = self._run_astar(nid, srcs, tgts, strict=1, max_iter=m_it)
                        if path is not None:
                            self._add_path(nid, path, TRACK_W)
                            tapped += 1
                            continue
                    failed.append((n, nid, p, srcs, px, py))
        # Pass 2 (5 rounds): For any still-unconnected plane pad, rip blocking dynamic segments, tap, and re-route
        for _p2 in range(5):
            still_failed = []
            for n, nid, p, srcs, px, py in failed:
                poly = plane_polys[n]
                pre_vias = [(x, y) for nn, x, y in PREWIRE['vias'] if nn == n]
                vias_now = [(vx, vy) for vx, vy in (pre_vias + self.routed_vias[nid]) if poly.contains(Point(vx, vy))]
                if not vias_now:
                    still_failed.append((n, nid, p, srcs, px, py))
                    continue
                vias_now.sort(key=lambda q: (q[0] - p.x) ** 2 + (q[1] - p.y) ** 2)
                tgts = [(tl, gx(vx), gy(vy)) for vx, vy in vias_now[:24] for tl in (0, 1, 2)]
                for tL, tpts, _ in self.routed_tracks[nid]:
                    for tx, ty in tpts[::max(1, len(tpts) // 6)]:
                        if math.hypot(tx - p.x, ty - p.y) < 30.0:
                            tgts.append((tL, gx(tx), gy(ty)))
                path = self._run_astar(nid, srcs, tgts, strict=1, max_iter=3000000)
                if path is not None:
                    self._add_path(nid, path, TRACK_W)
                    tapped += 1
                    continue
                probe = self._run_astar(nid, srcs, tgts, strict=0, rip_cost=200, via_cost=260, max_iter=2000000)
                if probe is None:
                    probe = self._run_astar(nid, srcs, tgts, strict=0, rip_cost=60, via_cost=180, max_iter=3000000)
                if probe is None:
                    still_failed.append((n, nid, p, srcs, px, py))
                    continue
                probe_ls = {}
                for pL, x, y in probe:
                    probe_ls.setdefault(pL, []).append((mm(x), mm(y)))
                probe_geoms = {pL: LineString(pts).buffer(TRACK_W + CLR + 0.05) if len(pts) > 1
                               else Point(pts[0]).buffer(TRACK_W + CLR + 0.05) for pL, pts in probe_ls.items()}
                probe_all = LineString([(mm(x), mm(y)) for _, x, y in probe]).buffer(VIA_D / 2.0 + TRACK_W / 2.0 + CLR + 0.05) if len(probe) > 1 else Point(mm(probe[0][1]), mm(probe[0][2])).buffer(VIA_D)
                blockers = []
                for other_nid, trks in self.routed_tracks.items():
                    if other_nid == nid or self.net_names[other_nid] in PLANES:
                        continue
                    hit = any(probe_geoms.get(tL) is not None and LineString(pts).intersects(probe_geoms[tL])
                              for tL, pts, _ in trks)
                    if not hit:
                        hit = any(probe_all.contains(Point(vx, vy)) for vx, vy in self.routed_vias.get(other_nid, ()))
                    if hit:
                        blockers.append(other_nid)
                if not blockers or len(blockers) > 60:
                    still_failed.append((n, nid, p, srcs, px, py))
                    continue
                snap_tr = {b: list(self.routed_tracks[b]) for b in blockers}
                snap_vi = {b: list(self.routed_vias[b]) for b in blockers}
                n_tr_before = len(self.routed_tracks[nid])
                n_vi_before = len(self.routed_vias[nid])
                for b in blockers:
                    self._rip_intersecting(b, probe_geoms, probe_all)
                # Try dropping a fresh via inside poly within 2.5 mm first, else route to existing plane vias
                poly = plane_polys[n]
                fresh_ok = False
                if poly.contains(Point(p.x, p.y)):
                    L0 = srcs[0][0]
                    for rad in range(0, int(4.0 / GRID), 2):
                        steps = max(1, int(2 * math.pi * rad / 2))
                        for k in range(steps):
                            a = 2 * math.pi * k / steps
                            vx = px + int(round(rad * math.cos(a)))
                            vy = py + int(round(rad * math.sin(a)))
                            if not self.lib.router_via_free(self.r, vx, vy, nid + 1):
                                continue
                            if not poly.contains(Point(mm(vx), mm(vy))):
                                continue
                            fpath = self._run_astar(nid, [(L0, px, py)], [(L0, vx, vy)], strict=1, via_cost=5000, max_iter=15000)
                            if fpath is not None:
                                self._add_path(nid, fpath, TRACK_W)
                                self.routed_vias[nid].append((mm(vx), mm(vy)))
                                self.lib.router_dyn_via(self.r, vx, vy, self.tv_rad, self.vv_rad, nid + 1, +1)
                                fresh_ok = True
                                break
                        if fresh_ok:
                            break
                if fresh_ok:
                    ok = all(self.route_net(b, max_iter=600000) for b in blockers)
                else:
                    path = self._run_astar(nid, srcs, tgts, strict=1, max_iter=1200000)
                    ok = False
                    if path is not None:
                        self._add_path(nid, path, TRACK_W)
                        ok = all(self.route_net(b, max_iter=600000) for b in blockers)
                if ok:
                    tapped += 1
                else:
                    self._stamp_net(nid, -1)
                    del self.routed_tracks[nid][n_tr_before:]
                    del self.routed_vias[nid][n_vi_before:]
                    self._stamp_net(nid, +1)
                    for b in blockers:
                        self._stamp_net(b, -1)
                        self.routed_tracks[b] = snap_tr[b]
                        self.routed_vias[b] = snap_vi[b]
                        self._stamp_net(b, +1)
                    still_failed.append((n, nid, p, srcs, px, py))
            failed = still_failed
            if not failed:
                break
        print(f'Plane pad taps: {tapped} tapped, {len(failed)} deferred to pour ({time.time() - t0:.2f}s)')
        return [(n, p.ref, p.pin) for n, _, p, *_ in failed]

    def optimize_in1_layer(self, step_penalty=20, via_penalty=120, rounds=5, max_detour_mm=25.0):
        """Strictly-monotonic Phase-2 outer-layer-first pass: lifts routed signal nets off In1.Cu
        onto F.Cu/B.Cu under high In1.Cu step/via penalties, keeping a re-route only if it succeeds
        strictly and reduces In1.Cu trace length by > 0.2 mm without excessive detour (0 regressions)."""
        t0 = time.time()
        def _net_lens(nid):
            in1_l = tot_l = 0.0
            for lay, pts, _ in self.routed_tracks.get(nid, ()):
                seg_l = sum(math.hypot(x2 - x1, y2 - y1) for (x1, y1), (x2, y2) in zip(pts, pts[1:]))
                tot_l += seg_l
                if lay == 2:
                    in1_l += seg_l
            return in1_l, tot_l

        prev_step = int(getattr(D, 'IN1_STEP_PENALTY', 1))
        prev_via = int(getattr(D, 'IN1_VIA_PENALTY', 0))
        self.lib.router_set_layer_cost(self.r, 2, int(step_penalty), int(via_penalty))
        total_saved = 0.0
        try:
            for rnd in range(1, rounds + 1):
                cands = []
                for nid in self.routed_tracks:
                    if self.net_names[nid] in PLANES:
                        continue
                    in1_l, _ = _net_lens(nid)
                    if in1_l > 0.05:
                        cands.append((in1_l, nid))
                cands.sort(reverse=True)
                lifted = 0
                saved_mm = 0.0
                for old_in1, nid in cands:
                    _, old_tot = _net_lens(nid)
                    snap_tr = list(self.routed_tracks[nid])
                    snap_vi = list(self.routed_vias[nid])
                    self._stamp_net(nid, -1)
                    self.routed_tracks[nid] = []
                    self.routed_vias[nid] = []
                    ok = self.route_net(nid, max_iter=1500000)
                    new_in1, new_tot = _net_lens(nid) if ok else (old_in1, old_tot)
                    if ok and (old_in1 - new_in1) > 0.2 and (new_tot - old_tot) < max_detour_mm:
                        lifted += 1
                        saved_mm += (old_in1 - new_in1)
                    else:
                        self._stamp_net(nid, -1)
                        self.routed_tracks[nid] = snap_tr
                        self.routed_vias[nid] = snap_vi
                        self._stamp_net(nid, +1)
                total_saved += saved_mm
                rem_in1 = sum(_net_lens(nid)[0] for nid in self.routed_tracks)
                print(f'In1.Cu lift-out round {rnd}: lifted {lifted}/{len(cands)} nets '
                      f'(-{saved_mm:.1f}mm -> {rem_in1:.1f}mm remaining, {time.time() - t0:.1f}s)')
                if lifted == 0:
                    break
        finally:
            self.lib.router_set_layer_cost(self.r, 2, prev_step, prev_via)
        return total_saved

    def _net_lower_bound_mm(self, nid):
        """Prim's octile-distance MST lower bound across all pads and prewire anchors of `nid`."""
        name = self.net_names[nid]
        pts = [(p.x, p.y) for p in self.pads if p.net == name]
        for t in PREWIRE['tracks']:
            if t[0] == name and t[2]:
                pts.append(tuple(t[2][0]))
                pts.append(tuple(t[2][-1]))
        for n, vx, vy in PREWIRE['vias']:
            if n == name:
                pts.append((vx, vy))
        if len(pts) <= 1:
            return 0.0
        n = len(pts)
        in_t = [False] * n
        in_t[0] = True
        def _oct(a, b):
            dx, dy = abs(a[0] - b[0]), abs(a[1] - b[1])
            return max(dx, dy) + 0.41421356 * min(dx, dy)
        best = [_oct(pts[0], pts[i]) for i in range(n)]
        tot = 0.0
        for _ in range(n - 1):
            u = min((i for i in range(n) if not in_t[i]), key=lambda i: best[i], default=-1)
            if u < 0:
                break
            in_t[u] = True
            tot += best[u]
            for i in range(n):
                if not in_t[i]:
                    d = _oct(pts[u], pts[i])
                    if d < best[i]:
                        best[i] = d
        return tot

    def optimize_detours(self, detour_ratio=1.35, min_saving_mm=3.0, via_equiv_mm=2.5, rounds=3):
        """Strictly-monotonic post-route detour & excess-via shortening pass.

        Early rip-up laps often leave frozen detours (2x-10x longer than the open path available once
        neighboring nets settle). Compares each routed signal net's effective length (`mm + via_equiv_mm * vias`)
        to its octile MST lower bound, rips & re-routes strictly (`strict=1`), and commits ONLY if the net stays
        fully connected, `In1.Cu` length does not grow, and effective length shrinks by >= `min_saving_mm`.
        """
        t0 = time.time()
        def _metrics(nid):
            tot_l = in1_l = 0.0
            for lay, pts, _ in self.routed_tracks.get(nid, ()):
                seg_l = sum(math.hypot(x2 - x1, y2 - y1) for (x1, y1), (x2, y2) in zip(pts, pts[1:]))
                tot_l += seg_l
                if lay == 2:
                    in1_l += seg_l
            nv = len(self.routed_vias.get(nid, ()))
            return tot_l, in1_l, nv, tot_l + via_equiv_mm * nv

        total_saved = 0.0
        for rnd in range(1, rounds + 1):
            cands = []
            for nid in list(self.routed_tracks):
                if self.net_names[nid] in PLANES or not self.routed_tracks[nid]:
                    continue
                tot_l, _, nv, eff = _metrics(nid)
                lb = max(1.0, self._net_lower_bound_mm(nid))
                if eff > lb * detour_ratio and (eff - lb) >= min_saving_mm:
                    cands.append((eff - lb, nid))
            cands.sort(reverse=True)
            improved = 0
            saved_rnd = 0.0
            for _, nid in cands:
                old_tot, old_in1, old_nv, old_eff = _metrics(nid)
                snap_tr = list(self.routed_tracks[nid])
                snap_vi = list(self.routed_vias[nid])
                self._stamp_net(nid, -1)
                self.routed_tracks[nid] = []
                self.routed_vias[nid] = []
                ok = self.route_net(nid, max_iter=1500000, strict=1)
                new_tot, new_in1, new_nv, new_eff = _metrics(nid) if ok else (old_tot, old_in1, old_nv, old_eff)
                if ok and new_in1 <= old_in1 + 0.05 and (old_eff - new_eff) >= min_saving_mm:
                    improved += 1
                    saved_rnd += (old_eff - new_eff)
                else:
                    self._stamp_net(nid, -1)
                    self.routed_tracks[nid] = snap_tr
                    self.routed_vias[nid] = snap_vi
                    self._stamp_net(nid, +1)
            total_saved += saved_rnd
            print(f'Detour shorten round {rnd}: shortened {improved}/{len(cands)} nets '
                  f'(-{saved_rnd:.1f}mm eff, {time.time() - t0:.1f}s)')
            if improved == 0:
                break
        return total_saved

    def _finish_stragglers(self, failed, order, t0):
        """2-level tree rip-up pass for the final ~20 stragglers: strictly monotonic (0 regressions)."""
        for rnd in range(1, 5):
            if not failed:
                break
            wins = 0
            for nid in list(failed):
                if self.route_net(nid, max_iter=1500000):
                    wins += 1
                    continue
                comps_before = len(self._net_components(nid))
                blockers, probe, pgeoms, pall = self._find_blockers(nid)
                if not blockers or len(blockers) > 36:
                    continue
                # Snapshot Level 1
                snap1_tr = {b: list(self.routed_tracks[b]) for b in blockers}
                snap1_vi = {b: list(self.routed_vias[b]) for b in blockers}
                snap_self_tr = list(self.routed_tracks[nid])
                snap_self_vi = list(self.routed_vias[nid])
                if probe:
                    for L, x, y in probe[::2]:
                        self.lib.router_bump_hist(self.r, L, x, y, 2, 20)
                for b in blockers:
                    self._rip_intersecting(b, pgeoms, pall)
                ok_self = self.route_net(nid, max_iter=1500000)
                comps_after = len(self._net_components(nid))
                improved = ok_self or (comps_after < comps_before)
                if not improved:
                    self._stamp_net(nid, -1)
                    self.routed_tracks[nid], self.routed_vias[nid] = snap_self_tr, snap_self_vi
                    self._stamp_net(nid, +1)
                    for b in blockers:
                        self._stamp_net(b, -1)
                        self.routed_tracks[b], self.routed_vias[b] = snap1_tr[b], snap1_vi[b]
                        self._stamp_net(b, +1)
                    continue
                broken1 = []
                for b in blockers:
                    if not self.route_net(b, max_iter=700000):
                        broken1.append(b)
                        if len(broken1) > 3:
                            break
                if not broken1:
                    wins += 1
                    continue
                # Level 2: try unblocking 1-3 broken Level-1 blockers without touching `nid`
                all_l2_ok = False
                l2_snaps = []  # [(b2_set, snap_tr, snap_vi, b1, b1_tr, b1_vi)]
                if len(broken1) <= 3:
                    all_l2_ok = True
                    protected = {nid} | set(broken1)
                    for b1 in broken1:
                        b1_tr = list(self.routed_tracks[b1])
                        b1_vi = list(self.routed_vias[b1])
                        b2s, pr2, pg2, pa2 = self._find_blockers(b1)
                        b2s = [x for x in b2s if x not in protected]
                        if not b2s or len(b2s) > 16:
                            all_l2_ok = False
                            break
                        s2_tr = {x: list(self.routed_tracks[x]) for x in b2s}
                        s2_vi = {x: list(self.routed_vias[x]) for x in b2s}
                        l2_snaps.append((b2s, s2_tr, s2_vi, b1, b1_tr, b1_vi))
                        for x in b2s:
                            self._rip_intersecting(x, pg2, pa2)
                        ok_b1 = self.route_net(b1, max_iter=800000)
                        if not ok_b1 or not all(self.route_net(x, max_iter=500000) for x in b2s):
                            all_l2_ok = False
                            break
                        protected.update(b2s)
                if all_l2_ok:
                    wins += 1
                    continue
                # Roll back Level 2 (in reverse), then Level 1
                for b2s, s2_tr, s2_vi, b1, b1_tr, b1_vi in reversed(l2_snaps):
                    for x in b2s:
                        self._stamp_net(x, -1)
                        self.routed_tracks[x], self.routed_vias[x] = s2_tr[x], s2_vi[x]
                        self._stamp_net(x, +1)
                    self._stamp_net(b1, -1)
                    self.routed_tracks[b1], self.routed_vias[b1] = b1_tr, b1_vi
                    self._stamp_net(b1, +1)
                self._stamp_net(nid, -1)
                self.routed_tracks[nid], self.routed_vias[nid] = snap_self_tr, snap_self_vi
                self._stamp_net(nid, +1)
                for b in blockers:
                    self._stamp_net(b, -1)
                    self.routed_tracks[b], self.routed_vias[b] = snap1_tr[b], snap1_vi[b]
                    self._stamp_net(b, +1)
            failed = [nid for nid in order if len(self._net_components(nid)) > 1]
            open_edges = sum(len(self._net_components(nid)) - 1 for nid in failed)
            print(f'  2-level straggler round {rnd}: {len(failed)} unrouted ({open_edges} open edges, +{wins} wins, {time.time() - t0:.1f}s)')
            if wins == 0:
                break
        return failed

    def _net_has_conflict(self, nid):
        """O(segs+vias) exact C check whether any routed copper of `nid` overlaps another dynamic net."""
        nval = nid + 1
        for L, pts, _ in self.routed_tracks[nid]:
            for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
                if self.lib.router_check_seg_conflict(self.r, L, gx(x0), gy(y0), gx(x1), gy(y1), nval):
                    return True
        for vx, vy in self.routed_vias[nid]:
            if self.lib.router_check_via_conflict(self.r, gx(vx), gy(vy), nval):
                return True
        return False

    def _qfn_surface_fanout(self):
        """Deterministic 5-chip QFN surface fanout pre-pass (inspired by KRT qfn_fanout / REPORT.md §3.2).
        Escapes outer-ring pads of U_P4, U_ADC, U_DAC, U_KBD, U_CHG on B.Cu to wide-pitched fanned tips
        before general routing so early passing traces cannot trap fine-pitch QFN pins."""
        t0 = time.time()
        qfn_refs = getattr(D, 'QFN_FANOUT_REFS', None)
        if qfn_refs is None:
            # Auto-detect fine-pitch SMD ICs/connectors (>= 8 small outer pads) + legacy defaults
            by_ref = collections.Counter(p.ref for p in self.pads if p.drill < 0 and max(p.w, p.h) < 1.5)
            qfn_refs = tuple(sorted(set(('U_P4', 'U_ADC', 'U_DAC', 'U_KBD', 'U_CHG', 'J_Q5')) |
                                    {r for r, cnt in by_ref.items() if cnt >= 12}))
        pre_tr_B = [LineString(t[2]).buffer(0.10) for t in PREWIRE['tracks'] if t[1] == 1]
        pre_vi = [Point(vx, vy).buffer(VIA_D / 2.0 + 0.10) for _, vx, vy in PREWIRE['vias']]
        fanned = 0
        for ref in qfn_refs:
            rpads = [p for p in self.pads if p.ref == ref and p.drill < 0 and max(p.w, p.h) < 1.5]
            if len(rpads) < 8:
                continue
            cx = sum(p.x for p in rpads) / len(rpads)
            cy = sum(p.y for p in rpads) / len(rpads)
            by_side = collections.defaultdict(list)
            for p in rpads:
                if not p.net or p.net in PLANES or p.net not in self.NID:
                    continue
                # Skip single-pad / NC nets and pads already connected to PREWIRE
                if sum(1 for q in self.pads if q.net == p.net) < 2:
                    continue
                pg = sbox(p.x - p.w / 2.0, p.y - p.h / 2.0, p.x + p.w / 2.0, p.y + p.h / 2.0)
                if any(g.intersects(pg) for g in pre_tr_B) or any(g.intersects(pg) for g in pre_vi):
                    continue
                dx, dy = p.x - cx, p.y - cy
                side = ('E' if dx > 0 else 'W') if abs(dx) > abs(dy) else ('S' if dy > 0 else 'N')
                by_side[side].append(p)
            norms = {'E': (1.0, 0.0, 0.0, 1.0), 'W': (-1.0, 0.0, 0.0, 1.0),
                     'S': (0.0, 1.0, 1.0, 0.0), 'N': (0.0, -1.0, 1.0, 0.0)}
            for side, spads in by_side.items():
                nx, ny, tx, ty = norms[side]
                # Sort along edge tangent and fan outward from center
                spads.sort(key=lambda p: (p.x - cx) * tx + (p.y - cy) * ty)
                mid = (len(spads) - 1) / 2.0
                order_idx = sorted(range(len(spads)), key=lambda i: abs(i - mid))
                for idx in order_idx:
                    p = spads[idx]
                    nid = self.NID[p.net]
                    off = idx - mid
                    sgn = 1.0 if off > 0 else (-1.0 if off < 0 else 0.0)
                    # Try staggered outward fanout distance (0.55..1.15 mm) on B.Cu (no vias)
                    for d_out in (0.65 + 0.06 * abs(off), 0.45):
                        ex = p.x + nx * (p.w / 2.0 * abs(nx) + p.h / 2.0 * abs(ny) + d_out) + tx * (sgn * 0.10 * abs(off))
                        ey = p.y + ny * (p.w / 2.0 * abs(nx) + p.h / 2.0 * abs(ny) + d_out) + ty * (sgn * 0.10 * abs(off))
                        if not (1.0 <= ex <= BOARD_W - 1.0 and 1.0 <= ey <= BOARD_H - 1.0):
                            continue
                        path = self._run_astar(nid, [(1, gx(p.x), gy(p.y))], [(1, gx(ex), gy(ey))],
                                               strict=1, via_cost=5000, max_iter=8000)
                        if path is not None and len(path) >= 2:
                            self._add_path(nid, path, TRACK_W)
                            fanned += 1
                            break
        print(f'QFN surface fanout pre-pass: {fanned} pins escaped ({time.time() - t0:.2f}s)')

    def _pre_tap_planes(self):
        """Short local GND plane-tap pre-pass ONLY for fine-pitch connector J_Q5 before signal routing
        can wall off its south row (5 vias total — zero congestion impact on the rest of the board)."""
        t0 = time.time()
        only_refs = set(getattr(D, 'PRE_TAP_REFS', {'J_Q5'}))
        plane_polys = {}
        for n in PLANES:
            sh = PLANE_SHAPES.get(n)
            if sh:
                plane_polys[n] = Polygon(sh[0], sh[1]).buffer(-0.40, join_style=2)
            else:
                plane_polys[n] = Polygon(getattr(D, 'BOARD_OUTLINE', [(0, 0), (BOARD_W, 0), (BOARD_W, BOARD_H), (0, BOARD_H)])).buffer(-0.40)
        tapped = 0
        for n in sorted(PLANES, key=lambda k: plane_polys[k].area):
            if n not in self.NID:
                continue
            nid = self.NID[n]
            nval = nid + 1
            poly = plane_polys[n]
            pre_vias = [(x, y) for nn, x, y in PREWIRE['vias'] if nn == n]
            pre_tr = [LineString(t[2]).buffer(0.1) for t in PREWIRE['tracks'] if t[0] == n]
            for p in self.pads:
                if p.net != n or p.drill > 0 or p.ref not in only_refs:
                    continue
                pt = Point(p.x, p.y)
                if not poly.contains(pt):
                    continue
                if any(pt.distance(Point(vx, vy)) < max(p.w, p.h) / 2.0 + VIA_D / 2.0 for vx, vy in pre_vias):
                    continue
                if any(g.intersects(pt.buffer(max(p.w, p.h) / 2.0 + 0.05)) for g in pre_tr):
                    continue
                lays = self.pad_layers[id(p)]
                L = lays[0]
                px, py = gx(p.x), gy(p.y)
                found = None
                for rad in range(int(0.85 / GRID), int(2.2 / GRID), 2):
                    steps = max(1, int(2 * math.pi * rad / 2))
                    for k in range(steps):
                        a = 2 * math.pi * k / steps
                        vx = px + int(round(rad * math.cos(a)))
                        vy = py + int(round(rad * math.sin(a)))
                        if not self.lib.router_via_free(self.r, vx, vy, nval):
                            continue
                        if not poly.contains(Point(mm(vx), mm(vy))):
                            continue
                        path = self._run_astar(nid, [(L, px, py)], [(L, vx, vy)], strict=1, via_cost=5000, max_iter=8000)
                        if path is not None:
                            found = (vx, vy, path)
                            break
                    if found:
                        break
                if found:
                    vx, vy, path = found
                    self._add_path(nid, path, TRACK_W)
                    self.routed_vias[nid].append((mm(vx), mm(vy)))
                    self.lib.router_dyn_via(self.r, vx, vy, self.tv_rad, self.vv_rad, nval, +1)
                    tapped += 1
        print(f'Pre-tap plane vias (J_Q5): {tapped} pads tapped ({time.time() - t0:.2f}s)')

    def _pre_route_out_of_plane(self):
        """Route the handful of GND/AGND pads that sit OUTSIDE their own plane polygon (e.g. MK_1/MK_3 AGND,
        C_MIC2N_30P GND) BEFORE general signal routing so they never get walled off 40 mm from their plane."""
        t0 = time.time()
        plane_polys = {}
        for n in PLANES:
            sh = PLANE_SHAPES.get(n)
            if sh:
                plane_polys[n] = Polygon(sh[0], sh[1]).buffer(-0.35, join_style=2)
            else:
                plane_polys[n] = Polygon(getattr(D, 'BOARD_OUTLINE', [(0, 0), (BOARD_W, 0), (BOARD_W, BOARD_H), (0, BOARD_H)])).buffer(-0.35)
        routed_oop = 0
        for n in PLANES:
            if n not in self.NID:
                continue
            nid = self.NID[n]
            poly = plane_polys[n]
            pre_vias = [(x, y) for nn, x, y in PREWIRE['vias'] if nn == n]
            oop_pads = [p for p in self.pads if p.net == n and not poly.contains(Point(p.x, p.y))]
            # Sort nearest-to-plane first so clusters (e.g. MK_1 + C_MK1_*) daisy-chain onto the first trace
            oop_pads.sort(key=lambda p: poly.distance(Point(p.x, p.y)))
            for p in oop_pads:
                vias_now = [(vx, vy) for vx, vy in (pre_vias + self.routed_vias[nid]) if poly.contains(Point(vx, vy))]
                if not vias_now:
                    continue
                vias_now.sort(key=lambda q: (q[0] - p.x) ** 2 + (q[1] - p.y) ** 2)
                tgts = [(tl, gx(vx), gy(vy)) for vx, vy in vias_now[:24] for tl in (0, 1, 2)]
                for tL, tpts, _ in self.routed_tracks[nid]:
                    for tx, ty in tpts[::max(1, len(tpts) // 8)]:
                        tgts.append((tL, gx(tx), gy(ty)))
                lays = self.pad_layers[id(p)]
                srcs = [(sl, gx(p.x), gy(p.y)) for sl in lays]
                path = self._run_astar(nid, srcs, tgts, strict=1, max_iter=1200000)
                if path is not None:
                    self._add_path(nid, path, TRACK_W)
                    routed_oop += 1
        print(f'Pre-routed out-of-plane pads: {routed_oop} ({time.time() - t0:.2f}s)')

    def run(self, resume_pkl=None, max_laps=55):
        t0 = time.time()
        # 0. Surface fanout pre-pass on fine-pitch QFNs + J_Q5 plane taps + out-of-plane plane pads
        if not resume_pkl:
            self._qfn_surface_fanout()
            self._pre_tap_planes()
        # 1. Order non-plane nets: short local signals first, then power buses, then long signals
        todo = []
        for nid, n in enumerate(self.net_names):
            if n in PLANES:
                continue
            comps = self._net_components(nid)
            if len(comps) <= 1:
                continue
            pts = [(x, y) for c in comps for _, x, y in c]
            span = (max(x for x, _ in pts) - min(x for x, _ in pts)) + (max(y for _, y in pts) - min(y for _, y in pts))
            if n in route.POWER_NETS:
                tier = 1
            elif span < 400:
                tier = 0
            else:
                tier = 2
            todo.append((tier, len(comps), span, nid))
        todo.sort()
        order = [nid for *_, nid in todo]

        if resume_pkl and os.path.exists(resume_pkl):
            prev = pickle.load(open(resume_pkl, 'rb'))
            n_pre_t, n_pre_v = len(PREWIRE['tracks']), len(PREWIRE['vias'])
            for nid, L, pts, w in prev['tracks'][n_pre_t:]:
                if self.net_names[nid] not in PLANES:
                    self.routed_tracks[nid].append((L, pts, w))
            for nid, vx, vy in prev['via_xy'][n_pre_v:]:
                if self.net_names[nid] not in PLANES:
                    self.routed_vias[nid].append((vx, vy))
            for nid in list(self.routed_tracks):
                self._stamp_net(nid, +1)
            failed = [nid for nid in order if len(self._net_components(nid)) > 1]
            print(f'Resumed from {resume_pkl}: {len(order) - len(failed)} routed, {len(failed)} open ({time.time() - t0:.1f}s)')
        else:
            failed = []
            for nid in order:
                if not self.route_net(nid, max_iter=350000):
                    failed.append(nid)
            print(f'Initial pass ({len(order)} nets): {len(order) - len(failed)} routed, {len(failed)} failed ({time.time() - t0:.1f}s)')

        # 2. Segment-level targeted rip-up with multi-cycle LNS shake & global monotonic improvement gate
        best_failed = list(failed)
        best_tr = {k: list(v) for k, v in self.routed_tracks.items()}
        best_vi = {k: list(v) for k, v in self.routed_vias.items()}
        stall = 0

        for lap in range(1, max_laps + 1):
            if not failed:
                break
            next_failed = []
            seen = set()
            # Multi-cycle LNS: shake on laps 1-8 (or 1-6 if resumed) and 16-20, 36-40; tighten in between
            in_shake = (lap <= 8 and not resume_pkl) or (16 <= lap <= 20) or (36 <= lap <= 40) or (resume_pkl and lap <= 6)
            max_broken = 3 if in_shake else 1
            max_blockers = 30 if in_shake else 26
            rot = (lap - 1) % max(1, len(failed))
            blk_votes = collections.Counter()
            for nid in failed[rot:] + failed[:rot]:
                if nid in seen:
                    continue
                seen.add(nid)
                if self.route_net(nid, max_iter=500000 if lap <= 15 else 1800000):
                    continue
                comps_before = len(self._net_components(nid))
                blockers, probe, pgeoms, pall = self._find_blockers(nid)
                for b in blockers:
                    blk_votes[b] += 1
                if not blockers or len(blockers) > max_blockers:
                    next_failed.append(nid)
                    continue
                snap_tr = {b: list(self.routed_tracks[b]) for b in blockers}
                snap_vi = {b: list(self.routed_vias[b]) for b in blockers}
                snap_self_tr = list(self.routed_tracks[nid])
                snap_self_vi = list(self.routed_vias[nid])
                if probe:
                    for L, x, y in probe[::2]:
                        self.lib.router_bump_hist(self.r, L, x, y, 2, 15)
                for b in blockers:
                    self._rip_intersecting(b, pgeoms, pall)
                ok_self = self.route_net(nid, max_iter=600000 if lap <= 15 else 2000000)
                comps_after = len(self._net_components(nid))
                improved_self = ok_self or (comps_after < comps_before)
                broken_b = []
                allow_broken = max_broken if ok_self else (1 if lap <= 20 else 0)
                if improved_self:
                    b_iter = 350000 if lap <= 15 else 1000000
                    for b in blockers:
                        if not self.route_net(b, max_iter=b_iter):
                            broken_b.append(b)
                            if len(broken_b) > allow_broken:
                                break
                if (ok_self and len(broken_b) <= max_broken) or (improved_self and len(broken_b) <= allow_broken):
                    if not ok_self:
                        next_failed.append(nid)
                    for b in broken_b:
                        next_failed.append(b)
                else:
                    self._stamp_net(nid, -1)
                    self.routed_tracks[nid] = snap_self_tr
                    self.routed_vias[nid] = snap_self_vi
                    self._stamp_net(nid, +1)
                    for b in blockers:
                        self._stamp_net(b, -1)
                        self.routed_tracks[b] = snap_tr[b]
                        self.routed_vias[b] = snap_vi[b]
                        self._stamp_net(b, +1)
                    next_failed.append(nid)
            # Recompute exact open nets so no net can ever be silently dropped
            failed = [nid for nid in order if len(self._net_components(nid)) > 1]
            if len(failed) < len(best_failed):
                best_failed = list(failed)
                best_tr = {k: list(v) for k, v in self.routed_tracks.items()}
                best_vi = {k: list(v) for k, v in self.routed_vias.items()}
                stall = 0
            else:
                stall += 1
            print(f'Rip-up lap {lap:2d}: {len(failed)} unrouted (best {len(best_failed)}, {time.time() - t0:.1f}s)')

            # Bully-net deadlock breaker: when 4 consecutive laps stall, rip the top 8 most-cited blockers
            # simultaneously, bump history on their tracks, route failed nets first, then re-route bullies!
            if stall >= 4 and failed and blk_votes and lap < max_laps - 3:
                bullies = [b for b, _ in blk_votes.most_common(12)
                           if self.net_names[b] not in PLANES and len(self.routed_tracks[b]) <= 24][:10]
                if bullies:
                    for b in bullies:
                        for L, pts, _ in self.routed_tracks[b]:
                            for gx0, gy0 in _seg_cells(pts)[::2]:
                                self.lib.router_bump_hist(self.r, L, gx0, gy0, 2, 30)
                        self._stamp_net(b, -1)
                        self.routed_tracks[b].clear()
                        self.routed_vias[b].clear()
                    # Route previously failed nets FIRST, then bullies
                    still = []
                    for nid in failed:
                        if not self.route_net(nid, max_iter=800000):
                            still.append(nid)
                    for b in bullies:
                        if not self.route_net(b, max_iter=800000):
                            still.append(b)
                    failed = list(dict.fromkeys(still))
                    stall = 0
                    if len(failed) < len(best_failed):
                        best_failed = list(failed)
                        best_tr = {k: list(v) for k, v in self.routed_tracks.items()}
                        best_vi = {k: list(v) for k, v in self.routed_vias.items()}
                    print(f'  Bully-rip ({len(bullies)} nets): -> {len(failed)} unrouted (best {len(best_failed)}, {time.time() - t0:.1f}s)')

        if len(failed) > len(best_failed):
            for k in list(set(self.routed_tracks) | set(self.routed_vias)):
                self._stamp_net(k, -1)
            self.routed_tracks = collections.defaultdict(list, best_tr)
            self.routed_vias = collections.defaultdict(list, best_vi)
            for k in list(set(self.routed_tracks) | set(self.routed_vias)):
                self._stamp_net(k, +1)
            failed = best_failed

        # Final high-budget strict sweep for any long nets that only hit max_iter
        if failed:
            failed = [nid for nid in failed if not self.route_net(nid, max_iter=2000000)]

        # 2b. 2-Level Tree Rip-Up for final stragglers
        if failed:
            failed = self._finish_stragglers(failed, order, t0)

        # 2c. Auto-promote stragglers: if <= 6 nets remain open, promote them to the VERY FRONT of `order`
        #     and re-route from scratch so they claim their corridors first, keeping the global best!
        if 0 < len(failed) <= 6 and not resume_pkl:
            saved_failed = list(failed)
            saved_tr = {k: list(v) for k, v in self.routed_tracks.items()}
            saved_vi = {k: list(v) for k, v in self.routed_vias.items()}
            fset = set(failed)
            promo_order = failed + [nid for nid in order if nid not in fset]
            for k in list(set(self.routed_tracks) | set(self.routed_vias)):
                self._stamp_net(k, -1)
            self.routed_tracks.clear()
            self.routed_vias.clear()
            self._qfn_surface_fanout()
            self._pre_tap_planes()
            p_failed = [nid for nid in promo_order if not self.route_net(nid, max_iter=400000)]
            print(f'Promoted pass ({len(failed)} stragglers first): {len(promo_order) - len(p_failed)} routed, {len(p_failed)} failed ({time.time() - t0:.1f}s)')
            p_best_f = list(p_failed)
            p_best_tr = {k: list(v) for k, v in self.routed_tracks.items()}
            p_best_vi = {k: list(v) for k, v in self.routed_vias.items()}
            for lap in range(1, 26):
                if not p_failed:
                    break
                seen = set()
                in_sh = lap <= 6 or 14 <= lap <= 17
                mb = 3 if in_sh else 1
                mblk = 30 if in_sh else 26
                rot = (lap - 1) % max(1, len(p_failed))
                for nid in p_failed[rot:] + p_failed[:rot]:
                    if nid in seen:
                        continue
                    seen.add(nid)
                    if self.route_net(nid, max_iter=600000):
                        continue
                    cb = len(self._net_components(nid))
                    blks, pr, pg, pa = self._find_blockers(nid)
                    if not blks or len(blks) > mblk:
                        continue
                    str_ = {b: list(self.routed_tracks[b]) for b in blks}
                    svi_ = {b: list(self.routed_vias[b]) for b in blks}
                    s_tr, s_vi = list(self.routed_tracks[nid]), list(self.routed_vias[nid])
                    if pr:
                        for L, x, y in pr[::2]:
                            self.lib.router_bump_hist(self.r, L, x, y, 2, 15)
                    for b in blks:
                        self._rip_intersecting(b, pg, pa)
                    ok_s = self.route_net(nid, max_iter=800000)
                    imp_s = ok_s or (len(self._net_components(nid)) < cb)
                    brk = []
                    ab = mb if ok_s else (1 if lap <= 17 else 0)
                    if imp_s:
                        for b in blks:
                            if not self.route_net(b, max_iter=450000):
                                brk.append(b)
                                if len(brk) > ab:
                                    break
                    if not ((ok_s and len(brk) <= mb) or (imp_s and len(brk) <= ab)):
                        self._stamp_net(nid, -1)
                        self.routed_tracks[nid], self.routed_vias[nid] = s_tr, s_vi
                        self._stamp_net(nid, +1)
                        for b in blks:
                            self._stamp_net(b, -1)
                            self.routed_tracks[b], self.routed_vias[b] = str_[b], svi_[b]
                            self._stamp_net(b, +1)
                p_failed = [nid for nid in promo_order if len(self._net_components(nid)) > 1]
                if len(p_failed) < len(p_best_f):
                    p_best_f = list(p_failed)
                    p_best_tr = {k: list(v) for k, v in self.routed_tracks.items()}
                    p_best_vi = {k: list(v) for k, v in self.routed_vias.items()}
                print(f'  Promoted lap {lap:2d}: {len(p_failed)} unrouted (best {len(p_best_f)}, {time.time() - t0:.1f}s)')
            if len(p_best_f) < len(saved_failed):
                for k in list(set(self.routed_tracks) | set(self.routed_vias)):
                    self._stamp_net(k, -1)
                self.routed_tracks = collections.defaultdict(list, p_best_tr)
                self.routed_vias = collections.defaultdict(list, p_best_vi)
                for k in list(set(self.routed_tracks) | set(self.routed_vias)):
                    self._stamp_net(k, +1)
                failed = p_best_f
                if failed:
                    failed = self._finish_stragglers(failed, promo_order, t0)
            else:
                for k in list(set(self.routed_tracks) | set(self.routed_vias)):
                    self._stamp_net(k, -1)
                self.routed_tracks = collections.defaultdict(list, saved_tr)
                self.routed_vias = collections.defaultdict(list, saved_vi)
                for k in list(set(self.routed_tracks) | set(self.routed_vias)):
                    self._stamp_net(k, +1)
                failed = saved_failed

        # 3. Plane pad taps (GND / AGND -> In2.Cu)
        self.route_plane_taps()

        # 3b. Optional Phase-2 strictly-monotonic In1.Cu lift-out pass (outer-layer-first optimization)
        opt_step = int(getattr(D, 'IN1_OPTIMIZE_STEP_PENALTY', 1))
        opt_via = int(getattr(D, 'IN1_OPTIMIZE_VIA_PENALTY', 0))
        if opt_step > 1 or opt_via > 0:
            self.optimize_in1_layer(step_penalty=opt_step, via_penalty=opt_via,
                                    rounds=int(getattr(D, 'IN1_OPTIMIZE_ROUNDS', 5)))

        # 3c. Optional Phase-2b strictly-monotonic detour & excess-via shortening pass
        if getattr(D, 'OPTIMIZE_DETOURS', False):
            self.optimize_detours(
                detour_ratio=float(getattr(D, 'DETOUR_RATIO', 1.35)),
                min_saving_mm=float(getattr(D, 'DETOUR_MIN_SAVING_MM', 3.0)),
                rounds=int(getattr(D, 'DETOUR_ROUNDS', 3)),
            )

        # 4. Assemble final tracks & vias (PREWIRE + routed) for output.py / kicad_export.py
        tracks = []
        vias = []
        for t in PREWIRE['tracks']:
            n, L, pts = t[:3]
            tw = t[3] if len(t) > 3 else route.width(n)
            tracks.append((self.NID[n], L, [tuple(p) for p in pts], tw))
        for n, x, y in PREWIRE['vias']:
            vias.append((self.NID[n], x, y))
        for nid, trks in self.routed_tracks.items():
            for L, pts, w in trks:
                tracks.append((nid, L, pts, w))
        for nid, vis in self.routed_vias.items():
            for x, y in vis:
                vias.append((nid, x, y))

        def held(nid, L, pt):
            return (any(v == nid and math.dist((x, y), pt) < VIA_D / 2.0 for v, x, y in vias) or
                    any(p.net == self.net_names[nid] and L in self.pad_layers[id(p)] and
                        abs(p.x - pt[0]) <= p.w / 2.0 and abs(p.y - pt[1]) <= p.h / 2.0 for p in self.pads))
        n_pre = len(PREWIRE['tracks'])                          # what the design fixed stays as drawn
        tracks[n_pre:] = square_joints(tracks, held)[n_pre:]

        unrouted_names = [self.net_names[nid] for nid in failed]
        summary = {
            'tracks': len(tracks),
            'vias': len(vias),
            'unrouted': unrouted_names,
            'elapsed_s': round(time.time() - t0, 2),
        }
        print('JSON_SUMMARY:', json.dumps(summary))
        return tracks, vias, summary


def main():
    args = sys.argv[1:]
    resume_pkl = None
    max_laps = 55
    pos = []
    i = 0
    while i < len(args):
        if args[i] == '--resume' and i + 1 < len(args):
            resume_pkl = args[i + 1]; i += 2
        elif args[i] == '--laps' and i + 1 < len(args):
            max_laps = int(args[i + 1]); i += 2
        else:
            pos.append(args[i]); i += 1
    out_pkl = pos[0] if pos else 'routed.pkl'
    fr = FastRouter()
    tracks, vias, summary = fr.run(resume_pkl=resume_pkl, max_laps=max_laps)
    with open(out_pkl, 'wb') as f:
        pickle.dump({'tracks': tracks, 'vias': {}, 'via_xy': vias, 'order': [], 'nfail': len(summary['unrouted']),
                     'G': route.G, 'exact': True, 'open_nets': summary['unrouted']}, f)
    print(f'wrote {out_pkl}: {summary["tracks"]} tracks, {summary["vias"]} vias, {len(summary["unrouted"])} unrouted in {summary["elapsed_s"]}s')


if __name__ == '__main__':
    main()
