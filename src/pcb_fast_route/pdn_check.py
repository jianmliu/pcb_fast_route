"""Merged-2D-copper finite-difference DC PDN resistance & IR-drop checker for KiCad PCBs.

Unions all segments, pads, and vias of a power net on each copper layer via Shapely
`unary_union` before rasterizing onto a uniform 2D grid and solving the sparse Laplace
system (G V = I). Overlapping same-net segments on the same layer are automatically
merged into a single copper shape and can NEVER be double-counted.

Physics & parsing highlights:
- Supports both single-line exported and KiCad 8/9/10 GUI re-saved multi-line `.kicad_pcb` files.
- Via barrels are modeled as physical Z-segmented cylinders (connecting only adjacent
  active copper layers along Z with resistance proportional to exact interlayer delta-Z,
  eliminating non-physical multi-layer bypass shortcuts).
- Collinear overlap detection requires near-parallel direction (`|u1.u2| >= cos(5 deg)`)
  so normal 45-deg / 90-deg T-junctions and crossings are never misclassified.
- Uses `scipy.sparse.linalg.spsolve` when SciPy is installed, and falls back seamlessly
  to a pure-NumPy Jacobi-preconditioned Conjugate Gradient solver so only `numpy` + `shapely`
  are required.
"""
from __future__ import annotations

import argparse
import collections
import math
from pathlib import Path

import numpy as np
import shapely
from shapely.geometry import LineString, Point, Polygon
from shapely.ops import unary_union

from .easyeda import board_text
from .sexpr import find, find_all, iter_sexpr_blocks, parse


def _net_name_of(node: list | None, net_table: dict[str, str]) -> str:
    if not node or len(node) < 2:
        return ""
    if len(node) >= 3:
        return str(node[2])
    tok = str(node[1])
    return net_table.get(tok, "" if tok.isdigit() else tok)


def parse_kicad_pcb_net(pcb_path: str | Path, net_name: str):
    """Extract `(segs, vias, pads)` belonging to `net_name` from a `.kicad_pcb` file.

    Returns:
      segs: [(x1, y1, x2, y2, width_mm, layer_name), ...]
      vias: [(x, y, size_mm, drill_mm), ...]
      pads: [(ref, pin, wx, wy, pw, ph, shape_name, pad_angle_deg, [layers]), ...]
    """
    txt = board_text(pcb_path)
    net_table: dict[str, str] = {}
    for blk in iter_sexpr_blocks(txt, "net"):
        n = parse(blk)
        if len(n) >= 3:
            net_table[str(n[1])] = str(n[2])

    segs = []
    for blk in iter_sexpr_blocks(txt, "segment"):
        if net_name not in blk and not any(f"(net {k})" in blk for k, v in net_table.items() if v == net_name):
            continue
        s = parse(blk)
        if _net_name_of(find(s, "net"), net_table) != net_name:
            continue
        st, en, w, lay = find(s, "start"), find(s, "end"), find(s, "width"), find(s, "layer")
        if st and en and w and lay:
            segs.append((float(st[1]), float(st[2]), float(en[1]), float(en[2]), float(w[1]), str(lay[1])))

    vias = []
    for blk in iter_sexpr_blocks(txt, "via"):
        s = parse(blk)
        if _net_name_of(find(s, "net"), net_table) != net_name:
            continue
        at, sz, dr = find(s, "at"), find(s, "size"), find(s, "drill")
        if at and sz and dr:
            vias.append((float(at[1]), float(at[2]), float(sz[1]), float(dr[1])))

    pads = []
    for blk in iter_sexpr_blocks(txt, "footprint"):
        f = parse(blk)
        ref = next((str(p[2]) for p in find_all(f, "property") if len(p) >= 3 and p[1] == "Reference"), "")
        if not ref:
            ref = next((str(t[2]) for t in find_all(f, "fp_text") if len(t) >= 3 and t[1] == "reference"), "")
        at = find(f, "at")
        if not at:
            continue
        fx, fy = float(at[1]), float(at[2])
        frot = float(at[3]) if len(at) >= 4 else 0.0
        fr = math.radians(frot)
        for p in find_all(f, "pad"):
            if _net_name_of(find(p, "net"), net_table) != net_name:
                continue
            pin = str(p[1])
            pshape = str(p[3]) if len(p) >= 4 else "rect"
            pat = find(p, "at")
            psz = find(p, "size")
            plays = find(p, "layers")
            if not (pat and psz and plays):
                continue
            u, v = float(pat[1]), float(pat[2])
            prot = float(pat[3]) if len(pat) >= 4 else frot
            wx = fx + u * math.cos(fr) + v * math.sin(fr)
            wy = fy - u * math.sin(fr) + v * math.cos(fr)
            pw, ph = float(psz[1]), float(psz[2])
            raw_lays = [str(x) for x in plays[1:]]
            lays = []
            if "*.Cu" in raw_lays:
                lays = ["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"]
            else:
                for L in ("F.Cu", "In1.Cu", "In2.Cu", "B.Cu"):
                    if L in raw_lays:
                        lays.append(L)
            if lays:
                pads.append((ref, pin, wx, wy, pw, ph, pshape, prot, lays))
    return segs, vias, pads


def detect_collinear_overlaps(segs, tol: float = 0.02, angle_tol_deg: float = 5.0, min_overlap: float = 0.05):
    """Detect same-layer segments that are truly collinear/parallel and overlap by > `min_overlap` mm."""
    cos_thresh = math.cos(math.radians(angle_tol_deg))
    overlaps = []
    by_lay = collections.defaultdict(list)
    for x1, y1, x2, y2, w, lay in segs:
        dx, dy = x2 - x1, y2 - y1
        L = math.hypot(dx, dy)
        if L > 1e-4:
            by_lay[lay].append((x1, y1, x2, y2, w, dx / L, dy / L, L))
    for lay, items in by_lay.items():
        for i in range(len(items)):
            x1, y1, x2, y2, w1, ux1, uy1, L1 = items[i]
            for j in range(i + 1, len(items)):
                a1, b1, a2, b2, w2, ux2, uy2, L2 = items[j]
                if abs(ux1 * ux2 + uy1 * uy2) < cos_thresh:
                    continue
                perp1 = abs((a1 - x1) * (-uy1) + (b1 - y1) * ux1)
                perp2 = abs((a2 - x1) * (-uy1) + (b2 - y1) * ux1)
                if max(perp1, perp2) > tol:
                    continue
                t1 = (a1 - x1) * ux1 + (b1 - y1) * uy1
                t2 = (a2 - x1) * ux1 + (b2 - y1) * uy1
                lo, hi = max(0.0, min(t1, t2)), min(L1, max(t1, t2))
                ov = hi - lo
                if ov > min_overlap:
                    overlaps.append((lay, ov, (x1, y1, x2, y2, w1), (a1, b1, a2, b2, w2)))
    return overlaps


def _pad_polygon(wx: float, wy: float, pw: float, ph: float, pshape: str, prot_deg: float):
    if pshape == "circle":
        return Point(wx, wy).buffer(max(pw, ph) / 2.0, quad_segs=12)
    a = math.radians(prot_deg)
    hw, hh = pw / 2.0, ph / 2.0
    ca, sa = math.cos(a), math.sin(a)
    return Polygon([
        (wx + dx * ca + dy * sa, wy - dx * sa + dy * ca)
        for dx, dy in ((-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh))
    ])


def _solve_linear_conductance(n_free: int, u_idx: np.ndarray, v_idx: np.ndarray, g_edge: np.ndarray, rhs: np.ndarray) -> np.ndarray:
    """Solve SPD Laplacian conductance system A x = rhs using SciPy spsolve or pure-NumPy preconditioned CG."""
    try:
        import scipy.sparse as sp
        import scipy.sparse.linalg as spla

        rows = []
        cols = []
        vals = []
        both = (u_idx >= 0) & (v_idx >= 0)
        if np.any(both):
            ub, vb, gb = u_idx[both], v_idx[both], g_edge[both]
            rows.extend([ub, vb, ub, vb])
            cols.extend([ub, vb, vb, ub])
            vals.extend([gb, gb, -gb, -gb])
        u_only = (u_idx >= 0) & (v_idx < 0)
        if np.any(u_only):
            rows.append(u_idx[u_only])
            cols.append(u_idx[u_only])
            vals.append(g_edge[u_only])
        v_only = (v_idx >= 0) & (u_idx < 0)
        if np.any(v_only):
            rows.append(v_idx[v_only])
            cols.append(v_idx[v_only])
            vals.append(g_edge[v_only])
        A = sp.csr_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(n_free, n_free))
        return np.asarray(spla.spsolve(A, rhs), dtype=np.float64)
    except ImportError:
        # Pure-NumPy vectorized Jacobi-preconditioned Conjugate Gradient fallback
        diag = np.zeros(n_free, dtype=np.float64)
        both = (u_idx >= 0) & (v_idx >= 0)
        ub, vb, gb = u_idx[both], v_idx[both], g_edge[both]
        np.add.at(diag, ub, gb)
        np.add.at(diag, vb, gb)
        u_only = (u_idx >= 0) & (v_idx < 0)
        if np.any(u_only):
            np.add.at(diag, u_idx[u_only], g_edge[u_only])
        v_only = (v_idx >= 0) & (u_idx < 0)
        if np.any(v_only):
            np.add.at(diag, v_idx[v_only], g_edge[v_only])

        inv_diag = np.where(diag > 1e-18, 1.0 / diag, 1.0)

        def matvec(x: np.ndarray) -> np.ndarray:
            y = diag * x
            if len(ub):
                diff = gb * (x[ub] - x[vb])
                # diag already holds +gb*x[ub] and +gb*x[vb], so subtract off-diagonal couplings
                np.add.at(y, ub, -gb * x[vb])
                np.add.at(y, vb, -gb * x[ub])
                _ = diff
            return y

        x = np.zeros(n_free, dtype=np.float64)
        r = rhs - matvec(x)
        z = inv_diag * r
        p = z.copy()
        rz = float(np.dot(r, z))
        tol_sq = (1e-10 * max(1.0, float(np.linalg.norm(rhs)))) ** 2
        for _ in range(max(500, min(15000, n_free * 4))):
            if float(np.dot(r, r)) <= tol_sq:
                break
            Ap = matvec(p)
            denom = float(np.dot(p, Ap))
            if denom <= 1e-30:
                break
            alpha = rz / denom
            x += alpha * p
            r -= alpha * Ap
            z = inv_diag * r
            rz_new = float(np.dot(r, z))
            p = z + (rz_new / max(rz, 1e-30)) * p
            rz = rz_new
        return x


def solve_merged_2d_pdn(
    pcb_path: str | Path,
    net_name: str,
    src_refs: set[str] | tuple[str, ...] | list[str],
    dst_refs: set[str] | tuple[str, ...] | list[str],
    grid_mm: float = 0.05,
    temp_c: float = 60.0,
    outer_um: float = 35.0,
    inner_um: float = 17.5,
    plating_um: float = 20.0,
    board_mm: float = 1.6,
    prepreg_mm: float = 0.10,
) -> dict:
    """Compute equivalent DC resistance (`r_eq_mohm`) between `src_refs` and `dst_refs` on `net_name`.

    `src_refs` / `dst_refs` accept either component references (`"U_3V3"`) or `"REF.PIN"` (`"U_3V3.6"`).
    """
    src_set, dst_set = set(src_refs), set(dst_refs)
    segs, vias, pads = parse_kicad_pcb_net(pcb_path, net_name)
    if not segs and not vias and not pads:
        raise ValueError(f"No copper found for net {net_name!r} in {pcb_path}")
    overlaps = detect_collinear_overlaps(segs)

    # Copper resistivity (IEC 60028 100% IACS: 1.678e-8 ohm*m at 20 C, alpha = 0.00393 / K)
    rho = 1.678e-8 * (1.0 + 0.00393 * (temp_c - 20.0))
    r_sq = {
        "F.Cu": rho / (outer_um * 1e-6),
        "B.Cu": rho / (outer_um * 1e-6),
        "In1.Cu": rho / (inner_um * 1e-6),
        "In2.Cu": rho / (inner_um * 1e-6),
    }
    z_layer = {
        "F.Cu": 0.0,
        "In1.Cu": (outer_um * 1e-3) + prepreg_mm + 0.5 * (inner_um * 1e-3),
        "In2.Cu": board_mm - ((outer_um * 1e-3) + prepreg_mm + 0.5 * (inner_um * 1e-3)),
        "B.Cu": board_mm,
    }

    layers = ["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"]
    geoms_by_lay: dict[str, list] = {L: [] for L in layers}
    for x1, y1, x2, y2, w, lay in segs:
        if lay in geoms_by_lay:
            geoms_by_lay[lay].append(LineString([(x1, y1), (x2, y2)]).buffer(w / 2.0, cap_style=1, join_style=1, quad_segs=8))
    for vx, vy, vs, _ in vias:
        vp = Point(vx, vy).buffer(vs / 2.0, quad_segs=12)
        for L in layers:
            if L in ("F.Cu", "B.Cu") or geoms_by_lay[L]:
                geoms_by_lay[L].append(vp)
    for ref, pin, wx, wy, pw, ph, pshape, prot, lays in pads:
        pg = _pad_polygon(wx, wy, pw, ph, pshape, prot)
        for L in lays:
            if L in geoms_by_lay:
                geoms_by_lay[L].append(pg)

    merged = {}
    active_layers = []
    minx, miny, maxx, maxy = 1e9, 1e9, -1e9, -1e9
    for L in layers:
        if not geoms_by_lay[L]:
            continue
        u = unary_union(geoms_by_lay[L])
        if u.is_empty:
            continue
        merged[L] = u
        active_layers.append(L)
        bx0, by0, bx1, by1 = u.bounds
        minx, miny = min(minx, bx0), min(miny, by0)
        maxx, maxy = max(maxx, bx1), max(maxy, by1)

    xs = np.arange(minx - grid_mm, maxx + 1.5 * grid_mm, grid_mm)
    ys = np.arange(miny - grid_mm, maxy + 1.5 * grid_mm, grid_mm)
    nx, ny = len(xs), len(ys)
    XX, YY = np.meshgrid(xs, ys, indexing="ij")

    next_id = 0
    layer_ids = {}
    for L in active_layers:
        mask = shapely.contains_xy(merged[L], XX, YY)
        ids = np.full((nx, ny), -1, dtype=np.int32)
        cnt = int(mask.sum())
        ids[mask] = np.arange(next_id, next_id + cnt, dtype=np.int32)
        next_id += cnt
        layer_ids[L] = ids

    edge_u_list, edge_v_list, edge_g_list = [], [], []
    for L in active_layers:
        ids = layer_ids[L]
        g_sheet = 1.0 / r_sq[L]
        m_h = (ids[:-1, :] >= 0) & (ids[1:, :] >= 0)
        if np.any(m_h):
            u_h, v_h = ids[:-1, :][m_h], ids[1:, :][m_h]
            edge_u_list.append(u_h)
            edge_v_list.append(v_h)
            edge_g_list.append(np.full(len(u_h), g_sheet, dtype=np.float64))
        m_v = (ids[:, :-1] >= 0) & (ids[:, 1:] >= 0)
        if np.any(m_v):
            u_v, v_v = ids[:, :-1][m_v], ids[:, 1:][m_v]
            edge_u_list.append(u_v)
            edge_v_list.append(v_v)
            edge_g_list.append(np.full(len(u_v), g_sheet, dtype=np.float64))

    # Z-segmented physical via barrel couplings between adjacent active layers
    for vx, vy, vs, vd in vias:
        a_via = math.pi * (plating_um * 1e-6) * ((vd * 1e-3) + (plating_um * 1e-6))
        ix = int(round((vx - xs[0]) / grid_mm))
        iy = int(round((vy - ys[0]) / grid_mm))
        rad_c = max(1, int(round((vs / 2.0) / grid_mm)))
        lay_cells = {}
        for L in active_layers:
            pts_L = []
            ids = layer_ids[L]
            for dx in range(-rad_c, rad_c + 1):
                for dy in range(-rad_c, rad_c + 1):
                    px, py = ix + dx, iy + dy
                    if 0 <= px < nx and 0 <= py < ny and ids[px, py] >= 0:
                        if math.hypot(xs[px] - vx, ys[py] - vy) <= vs / 2.0 + 1e-6:
                            pts_L.append((dx, dy, int(ids[px, py])))
            if pts_L:
                lay_cells[L] = pts_L
        present = sorted(lay_cells.keys(), key=lambda L: z_layer[L])
        for a in range(len(present) - 1):
            la, lb = present[a], present[a + 1]
            dz_m = max(1e-5, abs(z_layer[lb] - z_layer[la]) * 1e-3)
            r_seg = rho * dz_m / a_via
            map_a = {(dx, dy): nid for dx, dy, nid in lay_cells[la]}
            pairs = [(map_a[(dx, dy)], nid) for dx, dy, nid in lay_cells[lb] if (dx, dy) in map_a]
            if pairs:
                g_per = (1.0 / r_seg) / len(pairs)
                edge_u_list.append(np.array([p[0] for p in pairs], dtype=np.int32))
                edge_v_list.append(np.array([p[1] for p in pairs], dtype=np.int32))
                edge_g_list.append(np.full(len(pairs), g_per, dtype=np.float64))

    def _terminal_nodes(target_specs: set[str]) -> set[int]:
        nodes: set[int] = set()
        for ref, pin, wx, wy, pw, ph, pshape, prot, lays in pads:
            if ref not in target_specs and f"{ref}.{pin}" not in target_specs:
                continue
            pg = _pad_polygon(wx, wy, pw, ph, pshape, prot)
            for L in lays:
                if L not in layer_ids:
                    continue
                ids = layer_ids[L]
                m = shapely.contains_xy(pg, XX, YY) & (ids >= 0)
                if np.any(m):
                    nodes.update(int(v) for v in ids[m])
                else:
                    ix = min(nx - 1, max(0, int(round((wx - xs[0]) / grid_mm))))
                    iy = min(ny - 1, max(0, int(round((wy - ys[0]) / grid_mm))))
                    if ids[ix, iy] >= 0:
                        nodes.add(int(ids[ix, iy]))
        return nodes

    src_nodes = _terminal_nodes(src_set)
    dst_nodes = _terminal_nodes(dst_set)
    if not src_nodes:
        raise ValueError(f"Source {sorted(src_set)} not found on net {net_name!r}")
    if not dst_nodes:
        raise ValueError(f"Destination {sorted(dst_set)} not found on net {net_name!r}")
    if src_nodes & dst_nodes:
        return {"net": net_name, "r_eq_mohm": 0.0, "cells": next_id, "collinear_overlaps": overlaps}

    if not edge_u_list:
        raise ValueError(f"Disconnected copper between {sorted(src_set)} and {sorted(dst_set)} on {net_name!r}")

    all_u = np.concatenate(edge_u_list)
    all_v = np.concatenate(edge_v_list)
    all_g = np.concatenate(edge_g_list)

    # Check graph reachability from src_nodes to dst_nodes before solving
    adj: list[list[int]] = [[] for _ in range(next_id)]
    for u, v in zip(all_u.tolist(), all_v.tolist()):
        adj[u].append(v)
        adj[v].append(u)
    comp_vis = bytearray(next_id)
    q = collections.deque(src_nodes)
    for s in src_nodes:
        comp_vis[s] = 1
    while q:
        cur = q.popleft()
        for nb in adj[cur]:
            if not comp_vis[nb]:
                comp_vis[nb] = 1
                q.append(nb)
    dst_reached = {d for d in dst_nodes if comp_vis[d]}
    if not dst_reached:
        raise ValueError(f"Disconnected copper between {sorted(src_set)} and {sorted(dst_set)} on {net_name!r}")

    # Solve Dirichlet problem on reachable component: V(src)=1.0, V(dst_reached)=0.0
    remap = np.full(next_id, -3, dtype=np.int32)  # -3 = unreachable, -1 = V=1 (src), -2 = V=0 (dst)
    free_cnt = 0
    for idx in range(next_id):
        if not comp_vis[idx]:
            continue
        if idx in src_nodes:
            remap[idx] = -1
        elif idx in dst_reached:
            remap[idx] = -2
        else:
            remap[idx] = free_cnt
            free_cnt += 1

    ru = remap[all_u]
    rv = remap[all_v]
    # Direct src<->dst edges contribute directly to total current I
    direct_g = float(np.sum(all_g[((ru == -1) & (rv == -2)) | ((ru == -2) & (rv == -1))]))

    if free_cnt == 0:
        i_tot = direct_g
    else:
        rhs = np.zeros(free_cnt, dtype=np.float64)
        u_src = (ru == -1) & (rv >= 0)
        if np.any(u_src):
            np.add.at(rhs, rv[u_src], all_g[u_src])
        v_src = (rv == -1) & (ru >= 0)
        if np.any(v_src):
            np.add.at(rhs, ru[v_src], all_g[v_src])

        # Keep edges touching at least one free node; map boundary (-1 or -2) to -1 (grounded in homogeneous A)
        touch_free = ((ru >= 0) | (rv >= 0)) & (ru != -3) & (rv != -3)
        eu = np.where(ru[touch_free] >= 0, ru[touch_free], -1)
        ev = np.where(rv[touch_free] >= 0, rv[touch_free], -1)
        eg = all_g[touch_free]

        v_free = _solve_linear_conductance(free_cnt, eu, ev, eg, rhs)
        i_tot = direct_g
        if np.any(u_src):
            i_tot += float(np.sum(all_g[u_src] * (1.0 - v_free[rv[u_src]])))
        if np.any(v_src):
            i_tot += float(np.sum(all_g[v_src] * (1.0 - v_free[ru[v_src]])))

    if i_tot <= 1e-15:
        raise ValueError(f"Zero conductance between {sorted(src_set)} and {sorted(dst_set)} on {net_name!r}")

    r_eq_mohm = 1000.0 / i_tot
    return {
        "net": net_name,
        "r_eq_mohm": round(r_eq_mohm, 3),
        "cells": next_id,
        "active_layers": active_layers,
        "collinear_overlaps": overlaps,
    }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Merged-2D-copper DC PDN resistance checker")
    ap.add_argument("pcb", help="Path to .kicad_pcb")
    ap.add_argument("--net", required=True, help="Power net name (e.g. VBAT, V3V3, V5)")
    ap.add_argument("--src", required=True, nargs="+", help="Source ref(s) or ref.pin(s)")
    ap.add_argument("--dst", required=True, nargs="+", help="Destination ref(s) or ref.pin(s)")
    ap.add_argument("--grid", type=float, default=0.05, help="2D grid step in mm (default: 0.05)")
    ap.add_argument("--max-mohm", type=float, default=None, help="Fail with exit code 1 if resistance exceeds limit")
    args = ap.parse_args(argv)

    res = solve_merged_2d_pdn(args.pcb, args.net, set(args.src), set(args.dst), grid_mm=args.grid)
    print(f"{res['net']} ({','.join(args.src)} -> {','.join(args.dst)}): {res['r_eq_mohm']:.2f} mOhm "
          f"[{','.join(res['active_layers'])}, {res['cells']} cells, {len(res['collinear_overlaps'])} overlaps]")
    if args.max_mohm is not None and res["r_eq_mohm"] > args.max_mohm:
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
