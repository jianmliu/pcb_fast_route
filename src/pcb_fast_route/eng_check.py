"""Post-route engineering, signal-integrity, DFM, and opportunistic track-widening gate for KiCad PCBs.

Catches the real-world electrical, SI, and fabrication failures that pass standard KiCad DRC with `0 errors`:
  1. `supply`      -- Merged-2D-copper DC resistance (`pdn_check.py`) above `max_mohm`
  2. `cap`         -- IC (`U*`) supply pin farther than `max_cap_mm` (edge-to-edge) from nearest ground capacitor
  3. `thermal`     -- Exposed thermal pad with fewer than `min_vias` same-net vias within `max_via_mm`
  4. `plane_cut`   -- Signal/power tracks routed on solid reference plane layers (e.g. `In2.Cu` > 0 mm)
  5. `diff_skew`   -- Differential pair (`*_P`/`*_N` or `+*`/`-*`) intra-pair routed length mismatch > `max_skew_mm`
  6. `hs_via_3h`   -- Foreign vias encroaching within `min_hs_via_mm` (0.85 mm 3h antipad rule) of high-speed traces
  7. `via_in_pad`  -- Open vias encroaching on non-thermal SMD pads (solder wicking / tombstoning / VIPPO fee)
  8. `via_touch`   -- Foreign-net tracks touching/overlapping vias (`pcbnew.Save()` silently merges nets, hiding shorts!)
  9. `detour`      -- Routed nets whose `length + via_equiv_mm * vias` vastly exceeds their octile MST lower bound
 10. `crosstalk`   -- Sensitive analog/victim lines (`MIC*`, `AEC*`, `REF*`) running parallel within `< 0.45 mm` of clocks
 11. `plan_track_widening` -- Collision-free opportunistic track widening (`0.100 -> 0.105/0.115/0.127 mm` for JLC DFM,
                              `0.15/0.20/0.30 mm` for supply feeds) against all foreign copper, pads, and NPTH holes.
"""
from __future__ import annotations

import argparse
import collections
import json
import math
import re
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
from pathlib import Path

from shapely.geometry import LineString, Point, Polygon
from shapely.ops import polygonize, unary_union

from .easyeda import board_text, is_easyeda, write_back
from .pdn_check import solve_merged_2d_pdn
from .sexpr import find, find_all, iter_sexpr_blocks, parse

DEFAULT_RAIL_RE = re.compile(r"^(V\d|V3V3|VBAT$|VBUS|VSP$|VSN$|SYS$|A3V3|.*VDD)")
DEFAULT_VICTIM_RE = re.compile(r"^(MIC\d|MK\d|ADC_MICBIAS|AEC_|REF_[PN]$|CODEC_OUT|HP_[LR]$)", re.I)
DEFAULT_AGGRESSOR_RE = re.compile(r"^(I2S_|I2C_|SD_|SPI_|U0[TR]XD|.*PWM|.*CLK|BOOST_SW)", re.I)
DEFAULT_HS_RE = re.compile(r"^(DSI_|CSI_|USB_?D|SD_)", re.I)
DEFAULT_DIFF_PAIR_RE = re.compile(r"^(DSI|CSI|USB|LVDS|HDMI|PCIE|ETH|MIPI|MDI|SGMII|DP|DIFF|CLK)", re.I)
DEFAULT_GROUND = ("GND", "AGND")


@dataclass
class PadInfo:
    ref: str
    num: str
    net: str
    x: float
    y: float
    w: float
    h: float
    rot_deg: float
    shape_kind: str
    attr: str  # "smd", "thru_hole", "np_thru_hole"
    drill: float
    layers: tuple[str, ...]
    poly: Polygon


@dataclass
class SegmentInfo:
    idx: int
    net: str
    layer: str
    x1: float
    y1: float
    x2: float
    y2: float
    width: float

    @property
    def length(self) -> float:
        return math.hypot(self.x2 - self.x1, self.y2 - self.y1)


@dataclass
class ViaInfo:
    net: str
    x: float
    y: float
    size: float
    drill: float


@dataclass
class SilkItem:
    layer: str
    kind: str  # "text" or "line"
    ref: str
    geom: Polygon | LineString
    label: str = ""


@dataclass
class BoardGeometry:
    pcb_path: Path
    parts: dict[str, list[PadInfo]] = field(default_factory=dict)
    footprints: dict[str, tuple[float, float, float, str]] = field(default_factory=dict)  # ref -> (x, y, rot, layer)
    segments: list[SegmentInfo] = field(default_factory=list)
    vias: list[ViaInfo] = field(default_factory=list)
    npth_holes: list[tuple[float, float, float]] = field(default_factory=list)  # (x, y, drill)
    outline: Polygon | None = None
    silk_items: list[SilkItem] = field(default_factory=list)


def _net_of(node: list | None, net_table: dict[str, str]) -> str:
    if not node or len(node) < 2:
        return ""
    if len(node) >= 3:
        return str(node[2])
    tok = str(node[1])
    return net_table.get(tok, "" if tok.isdigit() else tok)


def _make_pad_poly(px: float, py: float, pw: float, ph: float, rot_deg: float, shape_kind: str) -> Polygon:
    if shape_kind == "circle":
        return Point(px, py).buffer(max(pw, ph) / 2.0, quad_segs=16)
    a = math.radians(rot_deg)
    hw, hh = pw / 2.0, ph / 2.0
    ca, sa = math.cos(a), math.sin(a)
    return Polygon([
        (px + dx * ca + dy * sa, py - dx * sa + dy * ca)
        for dx, dy in ((-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh))
    ])


def read_board_geometry(pcb_path: str | Path) -> BoardGeometry:
    """Parse footprints, pads, tracks, vias, board outline, NPTH holes, and silkscreen from `.kicad_pcb`."""
    path = Path(pcb_path)
    txt = board_text(path)
    tree = parse(txt)
    net_table: dict[str, str] = {}
    for n in find_all(tree, "net"):
        if len(n) >= 3:
            net_table[str(n[1])] = str(n[2])

    bg = BoardGeometry(pcb_path=path)

    # Edge.Cuts outline
    edge_lines = []
    for tag in ("gr_line", "gr_rect", "gr_poly"):
        for g in find_all(tree, tag):
            lay = find(g, "layer")
            if not lay or lay[1] != "Edge.Cuts":
                continue
            if tag == "gr_line":
                st, en = find(g, "start"), find(g, "end")
                if st and en:
                    edge_lines.append(LineString([(float(st[1]), float(st[2])), (float(en[1]), float(en[2]))]))
            elif tag == "gr_rect":
                st, en = find(g, "start"), find(g, "end")
                if st and en:
                    x0, y0, x1, y1 = float(st[1]), float(st[2]), float(en[1]), float(en[2])
                    edge_lines.append(LineString([(x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0)]))
            elif tag == "gr_poly":
                pts_node = find(g, "pts")
                if pts_node:
                    pts = [(float(xy[1]), float(xy[2])) for xy in find_all(pts_node, "xy")]
                    if len(pts) >= 3:
                        edge_lines.append(LineString(pts + [pts[0]]))
    if edge_lines:
        polys = list(polygonize(unary_union(edge_lines)))
        if polys:
            bg.outline = max(polys, key=lambda p: p.area)

    # Board-level silkscreen items
    for g in find_all(tree, "gr_text"):
        lay = find(g, "layer")
        at = find(g, "at")
        if not (lay and at) or "Silk" not in str(lay[1]):
            continue
        text_val = str(g[1])
        tx, ty = float(at[1]), float(at[2])
        eff = find(g, "effects")
        font = find(eff, "font") if eff else None
        sz = find(font, "size") if font else None
        ch_h = float(sz[1]) if (sz and len(sz) >= 2) else 1.0
        ch_w = float(sz[2]) if (sz and len(sz) >= 3) else ch_h
        approx_w = max(ch_w, len(text_val) * ch_w * 0.75)
        box_poly = _make_pad_poly(tx, ty, approx_w, ch_h, float(at[3]) if len(at) >= 4 else 0.0, "rect")
        bg.silk_items.append(SilkItem(layer=str(lay[1]), kind="text", ref="", geom=box_poly, label=text_val))

    for g in find_all(tree, "gr_line"):
        lay = find(g, "layer")
        st, en = find(g, "start"), find(g, "end")
        if lay and st and en and "Silk" in str(lay[1]):
            w_node = find(g, "width") or find(find(g, "stroke") or [], "width")
            sw = float(w_node[1]) if w_node else 0.12
            ls = LineString([(float(st[1]), float(st[2])), (float(en[1]), float(en[2]))]).buffer(sw / 2.0)
            bg.silk_items.append(SilkItem(layer=str(lay[1]), kind="line", ref="", geom=ls))

    # Footprints & pads
    for f in find_all(tree, "footprint"):
        ref = next((str(p[2]) for p in find_all(f, "property") if len(p) >= 3 and p[1] == "Reference"), "")
        if not ref:
            ref = next((str(t[2]) for t in find_all(f, "fp_text") if len(t) >= 3 and t[1] == "reference"), "")
        at = find(f, "at")
        if not at:
            continue
        fx, fy = float(at[1]), float(at[2])
        frot = float(at[3]) if len(at) >= 4 else 0.0
        flay_node = find(f, "layer")
        flay = str(flay_node[1]) if flay_node else "F.Cu"
        bg.footprints[ref] = (fx, fy, frot, flay)
        fr = math.radians(frot)

        for fl in find_all(f, "fp_line"):
            lay = find(fl, "layer")
            st, en = find(fl, "start"), find(fl, "end")
            if lay and st and en and "Silk" in str(lay[1]):
                u1, v1 = float(st[1]), float(st[2])
                u2, v2 = float(en[1]), float(en[2])
                p1 = (fx + u1 * math.cos(fr) + v1 * math.sin(fr), fy - u1 * math.sin(fr) + v1 * math.cos(fr))
                p2 = (fx + u2 * math.cos(fr) + v2 * math.sin(fr), fy - u2 * math.sin(fr) + v2 * math.cos(fr))
                w_node = find(fl, "width") or find(find(fl, "stroke") or [], "width")
                sw = float(w_node[1]) if w_node else 0.12
                bg.silk_items.append(SilkItem(layer=str(lay[1]), kind="fp_line", ref=ref, geom=LineString([p1, p2]).buffer(sw / 2.0)))

        for d in find_all(f, "pad"):
            num = str(d[1])
            attr = str(d[2]) if len(d) >= 3 else "smd"
            shape_kind = str(d[3]) if len(d) >= 4 else "rect"
            pat, psz, plays = find(d, "at"), find(d, "size"), find(d, "layers")
            if not (pat and psz):
                continue
            u, v = float(pat[1]), float(pat[2])
            prot = float(pat[3]) if len(pat) >= 4 else frot
            px = fx + u * math.cos(fr) + v * math.sin(fr)
            py = fy - u * math.sin(fr) + v * math.cos(fr)
            pw, ph = float(psz[1]), float(psz[2])
            dr_node = find(d, "drill")
            drill = 0.0
            if dr_node and len(dr_node) >= 2:
                try:
                    drill = float(dr_node[1])
                except ValueError:
                    drill = float(dr_node[2]) if len(dr_node) >= 3 else 0.0
            raw_lays = [str(x) for x in (plays[1:] if plays else [])]
            if "*.Cu" in raw_lays:
                lays = ("F.Cu", "In1.Cu", "In2.Cu", "B.Cu")
            else:
                lays = tuple(L for L in ("F.Cu", "In1.Cu", "In2.Cu", "B.Cu") if L in raw_lays)
            pnet = _net_of(find(d, "net"), net_table)
            poly = _make_pad_poly(px, py, pw, ph, prot, shape_kind)
            pad_info = PadInfo(
                ref=ref, num=num, net=pnet, x=px, y=py, w=pw, h=ph,
                rot_deg=prot, shape_kind=shape_kind, attr=attr, drill=drill,
                layers=lays, poly=poly,
            )
            bg.parts.setdefault(ref, []).append(pad_info)
            if attr == "np_thru_hole" and drill > 0:
                bg.npth_holes.append((px, py, drill))

    # Segments & vias
    for idx, s in enumerate(find_all(tree, "segment")):
        st, en, w, lay = find(s, "start"), find(s, "end"), find(s, "width"), find(s, "layer")
        if st and en and w and lay:
            bg.segments.append(SegmentInfo(
                idx=idx,
                net=_net_of(find(s, "net"), net_table),
                layer=str(lay[1]),
                x1=float(st[1]), y1=float(st[2]),
                x2=float(en[1]), y2=float(en[2]),
                width=float(w[1]),
            ))

    for v in find_all(tree, "via"):
        at, sz, dr = find(v, "at"), find(v, "size"), find(v, "drill")
        if at and sz and dr:
            bg.vias.append(ViaInfo(
                net=_net_of(find(v, "net"), net_table),
                x=float(at[1]), y=float(at[2]),
                size=float(sz[1]), drill=float(dr[1]),
            ))

    return bg


def check_decoupling_distances(
    board: BoardGeometry,
    max_cap_mm: float = 4.5,
    rail_regex: re.Pattern = DEFAULT_RAIL_RE,
    ground_nets: tuple[str, ...] = DEFAULT_GROUND,
) -> list[tuple[str, str]]:
    """Flag any IC (`U*`) supply pin farther than `max_cap_mm` (pad edge to pad edge) from a ground capacitor."""
    gnd_set = set(ground_nets)
    caps = [
        (a.net, a.poly, ref)
        for ref, pads in board.parts.items()
        if re.match(r"^C[_\d]", ref) and len(pads) == 2
        for a, b in ((pads[0], pads[1]), (pads[1], pads[0]))
        if b.net in gnd_set and a.net and a.net not in gnd_set
    ]
    findings = []
    for ref, pads in sorted(board.parts.items()):
        if not ref.startswith("U"):
            continue
        for p in pads:
            if p.net and rail_regex.match(p.net):
                d, cref = min(
                    ((p.poly.distance(cpoly), cr) for cnet, cpoly, cr in caps if cnet == p.net),
                    default=(math.inf, "none"),
                )
                if d > max_cap_mm:
                    msg = f"{p.net}: nearest capacitor {cref} is {d:.2f} mm away (limit {max_cap_mm} mm)" if d < math.inf else f"{p.net}: no bypass capacitor to {ground_nets}"
                    findings.append((f"cap {ref}.{p.num}", msg))
    return findings


def check_thermal_vias(
    board: BoardGeometry,
    min_vias: int = 2,
    max_via_mm: float = 0.5,
) -> list[tuple[str, str]]:
    """Flag exposed thermal pads on multi-pin ICs (`U*`) with fewer than `min_vias` same-net vias within `max_via_mm`."""
    findings = []
    for ref, pads in sorted(board.parts.items()):
        if not ref.startswith("U") or len(pads) < 6:
            continue
        areas = sorted(p.poly.area for p in pads)
        big = max(pads, key=lambda p: p.poly.area)
        if big.poly.area < 0.7 or big.poly.area < 4.0 * areas[len(areas) // 2]:
            continue
        if not big.net:
            continue
        cnt = sum(1 for v in board.vias if v.net == big.net and big.poly.distance(Point(v.x, v.y)) <= max_via_mm)
        if cnt < min_vias:
            findings.append((f"thermal {ref}", f"{big.net} exposed pad has {cnt} vias within {max_via_mm} mm (need >= {min_vias})"))
    return findings


def check_plane_integrity(
    board: BoardGeometry,
    solid_plane_layers: tuple[str, ...] = ("In2.Cu",),
) -> list[tuple[str, str]]:
    """Ensure dedicated reference ground plane layers (e.g. `In2.Cu`) have 0.0 mm of signal/power tracks cutting them."""
    by_lay: dict[str, dict[str, float]] = collections.defaultdict(lambda: collections.defaultdict(float))
    for s in board.segments:
        if s.layer in solid_plane_layers:
            by_lay[s.layer][s.net or "<unassigned>"] += s.length
    findings = []
    for lay in solid_plane_layers:
        if by_lay[lay]:
            tot = sum(by_lay[lay].values())
            top_nets = ", ".join(f"{n}={L:.1f}mm" for n, L in sorted(by_lay[lay].items(), key=lambda kv: -kv[1])[:6])
            findings.append((f"plane_cut {lay}", f"{tot:.2f} mm of tracks cut solid plane {lay} ({top_nets})"))
    return findings


def infer_diff_pairs(net_names: set[str], prefix_regex: re.Pattern | None = DEFAULT_DIFF_PAIR_RE) -> list[tuple[str, str]]:
    """Auto-detect high-speed differential pairs (`*_P`/`*_N`, `*+`/`*-`, `*_DP`/`*_DM`) from board net names."""
    pairs = []
    seen = set()
    for n in sorted(net_names):
        if n in seen:
            continue
        if prefix_regex is not None and not prefix_regex.match(n):
            continue
        mate = None
        if n.endswith("_P") and (n[:-2] + "_N") in net_names:
            mate = n[:-2] + "_N"
        elif n.endswith("P") and not n.endswith("_P") and (n[:-1] + "N") in net_names:
            mate = n[:-1] + "N"
        elif n.endswith("_DP") and (n[:-3] + "_DM") in net_names:
            mate = n[:-3] + "_DM"
        elif n.endswith("+") and (n[:-1] + "-") in net_names:
            mate = n[:-1] + "-"
        if mate:
            seen.add(n)
            seen.add(mate)
            pairs.append((n, mate))
    return pairs


def check_diff_pair_skew(
    board: BoardGeometry,
    pairs: list[tuple[str, str]] | None = None,
    max_skew_mm: float = 0.25,
) -> list[tuple[str, str]]:
    """Check intra-pair routed trace length mismatch (`|len(P) - len(N)| <= max_skew_mm`)."""
    len_by_net: dict[str, float] = collections.defaultdict(float)
    for s in board.segments:
        if s.net:
            len_by_net[s.net] += s.length
    if pairs is None:
        pairs = infer_diff_pairs(set(len_by_net.keys()))
    findings = []
    for np_, nn_ in pairs:
        lp, ln = len_by_net.get(np_, 0.0), len_by_net.get(nn_, 0.0)
        skew = abs(lp - ln)
        if skew > max_skew_mm:
            findings.append((f"diff_skew {np_}/{nn_}", f"|{lp:.2f} - {ln:.2f}| = {skew:.3f} mm > {max_skew_mm} mm"))
    return findings


def check_highspeed_via_guard(
    board: BoardGeometry,
    hs_regex: re.Pattern = DEFAULT_HS_RE,
    min_clearance_mm: float = 0.85,
    ground_nets: tuple[str, ...] = DEFAULT_GROUND,
) -> list[tuple[str, str]]:
    """Verify no foreign signal/power via punches an antipad within `min_clearance_mm` (0.85 mm 3h rule) of HS traces."""
    gnd_set = set(ground_nets)
    hs_segs = [s for s in board.segments if s.net and hs_regex.match(s.net) and s.layer in ("F.Cu", "B.Cu")]
    if not hs_segs:
        return []

    def _iface(net: str) -> str:
        for pfx in ("DSI", "CSI", "USB", "SD"):
            if net.upper().startswith(pfx):
                return pfx
        return net.split("_")[0]

    worst: dict[tuple[str, str], tuple[float, float, float]] = {}
    for s in hs_segs:
        ls = LineString([(s.x1, s.y1), (s.x2, s.y2)])
        sif = _iface(s.net)
        for v in board.vias:
            if not v.net or v.net in gnd_set or _iface(v.net) == sif:
                continue
            d = ls.distance(Point(v.x, v.y))
            if d < min_clearance_mm:
                key = (s.net, v.net)
                if key not in worst or d < worst[key][0]:
                    worst[key] = (d, v.x, v.y)
    return [
        (f"hs_via_3h {sn}<->{vn}", f"foreign via ({vx:.2f}, {vy:.2f}) is {d:.3f} mm from {sn} (need >= {min_clearance_mm} mm)")
        for (sn, vn), (d, vx, vy) in sorted(worst.items())
    ]


def check_via_in_smd_pads(
    board: BoardGeometry,
    allowed_thermal_pads: set[str] | None = None,
    min_ring_to_pad_mm: float = 0.0,
) -> list[tuple[str, str]]:
    """Flag open vias whose annular ring / drill intrudes on non-thermal SMD pads (solder-wicking & VIPPO hazard).

    Thermal exposed pads on QFNs/DFNs (area >= 0.7 mm^2 and >= 4x median pin area) are exempted automatically,
    plus any `REF` or `REF.PIN` listed in `allowed_thermal_pads`.
    """
    allow = set(allowed_thermal_pads or ())
    exempt_pads: set[tuple[str, str]] = set()
    for ref, pads in board.parts.items():
        if len(pads) >= 6:
            areas = sorted(p.poly.area for p in pads)
            big = max(pads, key=lambda p: p.poly.area)
            if big.poly.area >= 0.7 and big.poly.area >= 4.0 * areas[len(areas) // 2]:
                exempt_pads.add((ref, big.num))

    findings = []
    for ref, pads in sorted(board.parts.items()):
        if ref in allow:
            continue
        for p in pads:
            if p.attr != "smd" or (ref, p.num) in exempt_pads or f"{ref}.{p.num}" in allow:
                continue
            for v in board.vias:
                # Same-net via in/touching an SMD signal pad wicks solder away during reflow unless POFV-plugged;
                # foreign-net via touching a pad is a direct short.
                d_edge = p.poly.distance(Point(v.x, v.y)) - (v.size / 2.0)
                if d_edge < min_ring_to_pad_mm - 1e-4:
                    findings.append((
                        f"via_in_pad {ref}.{p.num}",
                        f"via ({v.net or '?'} @ {v.x:.2f}, {v.y:.2f}) intrudes into SMD pad ({p.net or '?'}, gap={d_edge:.3f} mm)",
                    ))
                    break
    return findings


def check_foreign_track_via_touches(
    board: BoardGeometry,
    min_gap_mm: float = 0.01,
) -> list[tuple[str, str]]:
    """Detect foreign-net tracks touching/overlapping vias (`pcbnew.Save()` silently merges the track's net into the via!)."""
    findings = []
    seen = set()
    for s in board.segments:
        ax, ay, bx, by = s.x1, s.y1, s.x2, s.y2
        dx, dy = bx - ax, by - ay
        k = dx * dx + dy * dy
        hw = s.width / 2.0
        for v in board.vias:
            if v.net == s.net:
                continue
            u = 0.0 if k == 0.0 else max(0.0, min(1.0, ((v.x - ax) * dx + (v.y - ay) * dy) / k))
            dist = math.hypot(v.x - ax - u * dx, v.y - ay - u * dy)
            limit = v.size / 2.0 + hw + min_gap_mm
            if dist <= limit:
                key = (s.net, v.net, round(v.x, 2), round(v.y, 2))
                if key not in seen:
                    seen.add(key)
                    findings.append((
                        f"via_touch {s.net}<->{v.net}",
                        f"{s.net} track on {s.layer} within {dist - v.size / 2.0 - hw:.3f} mm of {v.net} via at ({v.x:.2f}, {v.y:.2f})",
                    ))
    return findings


def _octile_mst_mm(pts: list[tuple[float, float]]) -> float:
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


def audit_detours_and_crosstalk(
    board: BoardGeometry,
    detour_ratio: float = 1.6,
    min_excess_mm: float = 10.0,
    via_equiv_mm: float = 2.5,
    victim_regex: re.Pattern = DEFAULT_VICTIM_RE,
    aggressor_regex: re.Pattern = DEFAULT_AGGRESSOR_RE,
    coupling_gap_mm: float = 0.45,
    max_parallel_mm: float = 6.0,
    ground_nets: tuple[str, ...] = DEFAULT_GROUND,
) -> dict:
    """Audit per-net routing detour vs. octile MST lower bound and parallel Victim<->Aggressor crosstalk length."""
    gnd_set = set(ground_nets)
    pads_by_net: dict[str, list[tuple[float, float]]] = collections.defaultdict(list)
    for pads in board.parts.values():
        for p in pads:
            if p.net and p.net not in gnd_set:
                pads_by_net[p.net].append((p.x, p.y))

    len_by_net: dict[str, float] = collections.defaultdict(float)
    in_gnd_by_net: dict[str, float] = collections.defaultdict(float)
    segs_by_net: dict[str, list[SegmentInfo]] = collections.defaultdict(list)
    for s in board.segments:
        if s.net and s.net not in gnd_set:
            L = s.length
            len_by_net[s.net] += L
            segs_by_net[s.net].append(s)
            if s.layer in ("In1.Cu", "In2.Cu"):
                in_gnd_by_net[s.net] += L

    vias_by_net: dict[str, int] = collections.Counter(v.net for v in board.vias if v.net and v.net not in gnd_set)

    detours = []
    net_stats = {}
    for net, routed_mm in sorted(len_by_net.items()):
        lb = _octile_mst_mm(pads_by_net.get(net, []))
        nv = vias_by_net.get(net, 0)
        eff = routed_mm + via_equiv_mm * nv
        ratio = eff / lb if lb > 1e-3 else 1.0
        net_stats[net] = {
            "routed_mm": round(routed_mm, 2),
            "vias": nv,
            "inner_mm": round(in_gnd_by_net.get(net, 0.0), 2),
            "lower_bound_mm": round(lb, 2),
            "eff_ratio": round(ratio, 2),
        }
        if lb >= 2.0 and ratio > detour_ratio and (eff - lb) >= min_excess_mm:
            detours.append((
                f"detour {net}",
                f"routed {routed_mm:.1f} mm + {nv} vias (eff {eff:.1f} mm) vs lower bound {lb:.1f} mm ({ratio:.2f}x)",
            ))

    # Victim <-> Aggressor parallel coupling audit (center-to-center < coupling_gap_mm on same or adjacent signal layer)
    aggr_halos: dict[tuple[str, str], object] = {}
    for anet, asegs in segs_by_net.items():
        if not aggressor_regex.match(anet):
            continue
        by_lay = collections.defaultdict(list)
        for s in asegs:
            if s.length > 1e-4:
                by_lay[s.layer].append(LineString([(s.x1, s.y1), (s.x2, s.y2)]).buffer(coupling_gap_mm))
        for lay, gs in by_lay.items():
            aggr_halos[(anet, lay)] = unary_union(gs)

    crosstalk = []
    coupled_pairs = {}
    for vnet, vsegs in sorted(segs_by_net.items()):
        if not victim_regex.match(vnet):
            continue
        by_lay = collections.defaultdict(list)
        for s in vsegs:
            if s.length > 1e-4:
                by_lay[s.layer].append(LineString([(s.x1, s.y1), (s.x2, s.y2)]))
        for (anet, alay), halo in sorted(aggr_halos.items()):
            if anet == vnet or alay not in by_lay:
                continue
            v_union = unary_union(by_lay[alay])
            inter = v_union.intersection(halo)
            par_mm = inter.length if not inter.is_empty else 0.0
            if par_mm > 0.5:
                coupled_pairs[f"{vnet}<->{anet}@{alay}"] = round(par_mm, 2)
            if par_mm > max_parallel_mm:
                crosstalk.append((
                    f"crosstalk {vnet}<->{anet}",
                    f"{par_mm:.1f} mm parallel within {coupling_gap_mm} mm on {alay} (limit {max_parallel_mm} mm)",
                ))

    return {
        "detour_findings": detours,
        "crosstalk_findings": crosstalk,
        "net_stats": net_stats,
        "coupled_pairs_mm": coupled_pairs,
    }


def plan_track_widening(
    board: BoardGeometry,
    min_signal_w: float = 0.105,
    signal_widths: tuple[float, ...] = (0.105, 0.115, 0.127),
    supply_nets: tuple[str, ...] = ("SYS", "V5", "VBAT", "V3V3", "VBUS"),
    supply_widths: tuple[float, ...] = (0.15, 0.20, 0.30),
    base_clearance: float = 0.10,
    npth_clearance: float = 0.30,
) -> dict:
    """Compute collision-free track width upgrades for thin (< `min_signal_w`) and supply tracks.

    Mirrors `widen_module_tracks.py` / `wide_fixes.thicken()` using pure Shapely spatial indexing
    (no `pcbnew` binary required): each thin segment gets the widest candidate width that preserves
    required clearance to all foreign tracks, vias, pads, and NPTH holes.

    Returns `{seg_idx: new_width_mm, ...}` plus summary stats.
    """
    sig_sorted = tuple(sorted(signal_widths))
    sup_sorted = tuple(sorted(supply_widths))
    sup_set = set(supply_nets)

    # Spatial 1 mm bucket index over all obstacles: (net, layers_set, shapely_geom, is_npth)
    obstacles: list[tuple[str, set[str], object, bool]] = []
    seg_obs_idx: dict[int, int] = {}

    for s in board.segments:
        g = LineString([(s.x1, s.y1), (s.x2, s.y2)]).buffer(s.width / 2.0, cap_style=1)
        seg_obs_idx[s.idx] = len(obstacles)
        obstacles.append((s.net, {s.layer}, g, False))
    for v in board.vias:
        obstacles.append((v.net, {"F.Cu", "In1.Cu", "In2.Cu", "B.Cu"}, Point(v.x, v.y).buffer(v.size / 2.0), False))
    for pads in board.parts.values():
        for p in pads:
            if p.attr == "np_thru_hole" and p.drill > 0:
                continue
            obstacles.append((p.net, set(p.layers), p.poly, False))
    for hx, hy, hd in board.npth_holes:
        obstacles.append(("", {"F.Cu", "In1.Cu", "In2.Cu", "B.Cu"}, Point(hx, hy).buffer(hd / 2.0), True))

    buckets: dict[tuple[int, int], list[int]] = collections.defaultdict(list)

    def _cells(bounds, margin=0.45):
        x0, y0, x1, y1 = bounds
        return [
            (ix, iy)
            for ix in range(int(math.floor(x0 - margin)), int(math.floor(x1 + margin)) + 1)
            for iy in range(int(math.floor(y0 - margin)), int(math.floor(y1 + margin)) + 1)
        ]

    for oi, (_, _, g, _) in enumerate(obstacles):
        for c in _cells(g.bounds):
            buckets[c].append(oi)

    thin_segs = [
        s for s in board.segments
        if s.width < min_signal_w - 1e-4 or (s.net in sup_set and s.width < sup_sorted[-1] - 1e-4)
    ]
    new_widths: dict[int, float] = {}

    for w_cand in sig_sorted + sup_sorted:
        is_sup_tier = w_cand in sup_sorted and w_cand not in sig_sorted
        req_gap = max(min(w_cand, sig_sorted[-1]), min_signal_w) if w_cand > min_signal_w else base_clearance
        if is_sup_tier:
            req_gap = max(req_gap, sig_sorted[-1])
        for s in thin_segs:
            if s.width >= w_cand - 1e-4:
                continue
            if is_sup_tier and s.net not in sup_set:
                continue
            center_ls = LineString([(s.x1, s.y1), (s.x2, s.y2)])
            cand_geom = center_ls.buffer(w_cand / 2.0, cap_style=1)
            near_ids = {oi for c in _cells(cand_geom.bounds) for oi in buckets.get(c, ())}
            blocked = False
            for oi in near_ids:
                onet, olays, ogeom, is_npth = obstacles[oi]
                if not is_npth and (onet == s.net or s.layer not in olays):
                    continue
                gap_need = npth_clearance if is_npth else req_gap
                if cand_geom.distance(ogeom) < gap_need - 1e-4:
                    blocked = True
                    break
            if not blocked:
                new_widths[s.idx] = w_cand
                # Update obstacle radius in-place so neighbor tracks respect widened copper
                obstacles[seg_obs_idx[s.idx]] = (s.net, {s.layer}, cand_geom, False)

    still_thin = [
        s for s in board.segments
        if min(new_widths.get(s.idx, s.width), 999.0) < min_signal_w - 1e-4
    ]
    return {
        "upgrades": new_widths,
        "upgraded_count": len(new_widths),
        "remaining_below_min_count": len(still_thin),
        "remaining_below_min_mm": round(sum(s.length for s in still_thin), 3),
    }


def apply_track_widening_to_pcb(pcb_path: str | Path, out_path: str | Path | None = None, **kwargs) -> dict:
    """Run `plan_track_widening` on `pcb_path` and rewrite upgraded `(segment ... (width W) ...)` blocks."""
    src = Path(pcb_path)
    dst = Path(out_path) if out_path else src
    board = read_board_geometry(src)
    plan = plan_track_widening(board, **kwargs)
    upgrades: dict[int, float] = plan["upgrades"]
    if not upgrades and dst == src:
        return plan

    txt = board_text(src)
    out_chunks = []
    last = 0
    seg_idx = 0
    pat = re.compile(r"\(segment(?=[\s)])")
    pos = 0
    n = len(txt)
    while True:
        m = pat.search(txt, pos)
        if not m:
            break
        start = m.start()
        depth, in_str, esc, i = 0, False, False, start
        while i < n:
            ch = txt[i]
            if in_str:
                if esc:
                    esc = False
                elif ch == "\\":
                    esc = True
                elif ch == '"':
                    in_str = False
            else:
                if ch == '"':
                    in_str = True
                elif ch == "(":
                    depth += 1
                elif ch == ")":
                    depth -= 1
                    if depth == 0:
                        blk = txt[start : i + 1]
                        if seg_idx in upgrades:
                            nw = upgrades[seg_idx]
                            blk = re.sub(r"\(width\s+[-+0-9.eE]+\)", f"(width {nw:.3f}".rstrip("0").rstrip(".") + ")", blk, count=1)
                        out_chunks.append(txt[last:start])
                        out_chunks.append(blk)
                        last = i + 1
                        pos = i + 1
                        seg_idx += 1
                        break
            i += 1
        else:
            break
    out_chunks.append(txt[last:])
    if is_easyeda(dst):
        write_back(src, "".join(out_chunks), dst)
    else:
        dst.write_text("".join(out_chunks), encoding="utf-8")
    return plan


def check_board(
    pcb_path: str | Path,
    supplies: list[tuple[str, str, str]] | None = None,
    limits: dict | None = None,
    accept: dict[str, str] | None = None,
) -> tuple[list[tuple[str, str]], list[tuple[str, str]]]:
    """Run all post-route engineering gates on `pcb_path`.

    Returns `(findings, notes)` where `findings` are unaccepted failures (including stale `accept` keys!).
    """
    lim = {
        "max_mohm": 50.0,
        "max_cap_mm": 4.0,
        "min_vias": 2,
        "max_via_mm": 1.0,
        "solid_planes": ["In2.Cu"],
        "max_skew_mm": 0.25,
        "min_hs_via_mm": 0.85,
        "check_via_in_pad": True,
        "allowed_via_in_pad": [],
    }
    if limits:
        lim.update(limits)

    pcb = Path(pcb_path)
    board = read_board_geometry(pcb)
    found: dict[str, str] = {}
    notes: list[tuple[str, str]] = []

    if supplies:
        def _solve_one(way):
            net, src_ref, dst_ref = way
            return solve_merged_2d_pdn(pcb, net, {src_ref}, {dst_ref}, grid_mm=0.1)["r_eq_mohm"]

        with ThreadPoolExecutor(min(4, len(supplies))) as pool:
            for way, r_mohm in zip(supplies, pool.map(_solve_one, supplies)):
                key = "supply " + " ".join(way)
                text = f"{r_mohm:.1f} mOhm (limit {lim['max_mohm']} mOhm)"
                notes.append((key, text))
                if r_mohm > lim["max_mohm"]:
                    found[key] = text

    found.update(check_decoupling_distances(board, max_cap_mm=float(lim["max_cap_mm"])))
    found.update(check_thermal_vias(board, min_vias=int(lim["min_vias"]), max_via_mm=float(lim["max_via_mm"])))
    found.update(check_plane_integrity(board, solid_plane_layers=tuple(lim["solid_planes"])))
    found.update(check_diff_pair_skew(board, max_skew_mm=float(lim["max_skew_mm"])))
    found.update(check_highspeed_via_guard(board, min_clearance_mm=float(lim["min_hs_via_mm"])))
    found.update(check_foreign_track_via_touches(board))
    if lim.get("check_via_in_pad", True):
        found.update(check_via_in_smd_pads(board, allowed_thermal_pads=set(lim.get("allowed_via_in_pad", ()))))

    for key, reason in (accept or {}).items():
        if key in found:
            notes.append((key, f"{found.pop(key)}; accepted: {reason}"))
        else:
            found[key] = "is on the accept list but no longer occurs: remove stale exception"

    return list(found.items()), notes


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Post-route PCB engineering, SI, and DFM gate")
    ap.add_argument("target", nargs="*", help="Board .kicad_pcb path(s) or board names when --config is used")
    ap.add_argument("--config", help="JSON config file with limits, supplies, and accepted findings")
    ap.add_argument("--audit-routing", action="store_true", help="Also print detour & crosstalk audit")
    args = ap.parse_args(argv)

    bad = 0
    if args.config:
        cfg_path = Path(args.config)
        data = json.loads(cfg_path.read_text(encoding="utf-8"))
        base_dir = cfg_path.parent
        names = args.target or list(data["boards"].keys())
        for name in names:
            bcfg = data["boards"][name]
            pcb = Path(bcfg["pcb"])
            if not pcb.is_absolute():
                pcb = (base_dir / pcb) if (base_dir / pcb).exists() else pcb
            lim = dict(data.get("limits", {}))
            lim.update(bcfg.get("limits", {}))
            found, notes = check_board(pcb, supplies=bcfg.get("supplies"), limits=lim, accept=bcfg.get("accept"))
            bad += len(found)
            print(f"== {name}: {len(found)} findings")
            for k, t in found:
                print(f"  FAIL {k}: {t}")
            for k, t in notes:
                print(f"       {k}: {t}")
    else:
        for p in args.target:
            found, notes = check_board(p)
            bad += len(found)
            print(f"== {p}: {len(found)} findings")
            for k, t in found:
                print(f"  FAIL {k}: {t}")
            for k, t in notes:
                print(f"       {k}: {t}")
            if args.audit_routing:
                audit = audit_detours_and_crosstalk(read_board_geometry(p))
                for k, t in audit["detour_findings"] + audit["crosstalk_findings"]:
                    print(f"  WARN {k}: {t}")
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
