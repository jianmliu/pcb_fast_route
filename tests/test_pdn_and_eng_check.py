"""Unit tests for `pdn_check.py` (2D Laplace PDN solver) and `eng_check.py` (beyond-DRC engineering gates)."""
from pathlib import Path

from pcb_fast_route.eng_check import (
    apply_track_widening_to_pcb,
    audit_detours_and_crosstalk,
    check_board,
    check_decoupling_distances,
    check_diff_pair_skew,
    check_foreign_track_via_touches,
    check_highspeed_via_guard,
    check_plane_integrity,
    check_thermal_vias,
    check_via_in_smd_pads,
    plan_track_widening,
    read_board_geometry,
)
from pcb_fast_route.pdn_check import solve_merged_2d_pdn


SAMPLE_PCB = """(kicad_pcb (version 20240108) (generator "test")
  (net 0 "")
  (net 1 "GND")
  (net 2 "VBAT")
  (net 3 "V3V3")
  (net 4 "DSI_D0_P")
  (net 5 "DSI_D0_N")
  (net 6 "MIC1_P")
  (net 7 "I2S_BCLK")
  (gr_rect (start 0 0) (end 50 40) (layer "Edge.Cuts") (width 0.1))

  (footprint "Package_DFN_QFN:QFN-16" (layer "B.Cu") (at 30 15 0)
    (property "Reference" "U_CHG")
    (pad "1" smd rect (at -1.5 0) (size 0.8 0.4) (layers "B.Cu") (net 2 "VBAT"))
    (pad "2" smd rect (at 1.5 0) (size 0.8 0.4) (layers "B.Cu") (net 3 "V3V3"))
    (pad "3" smd rect (at 0 -1.5) (size 0.4 0.8) (layers "B.Cu") (net 4 "DSI_D0_P"))
    (pad "4" smd rect (at 0.5 -1.5) (size 0.4 0.8) (layers "B.Cu") (net 5 "DSI_D0_N"))
    (pad "5" smd rect (at -0.5 1.5) (size 0.4 0.8) (layers "B.Cu") (net 6 "MIC1_P"))
    (pad "6" smd rect (at 0.5 1.5) (size 0.4 0.8) (layers "B.Cu") (net 7 "I2S_BCLK"))
    (pad "7" smd rect (at 0 0) (size 1.8 1.8) (layers "B.Cu") (net 1 "GND"))
  )

  (footprint "Connector:BAT" (layer "B.Cu") (at 8.5 15 0)
    (property "Reference" "J_BAT")
    (pad "1" smd rect (at 0 0) (size 1.2 1.2) (layers "B.Cu") (net 2 "VBAT"))
  )

  (footprint "Cap:C_0402" (layer "B.Cu") (at 42 15 0)
    (property "Reference" "C_FAR")
    (pad "1" smd rect (at -0.5 0) (size 0.5 0.6) (layers "B.Cu") (net 3 "V3V3"))
    (pad "2" smd rect (at 0.5 0) (size 0.5 0.6) (layers "B.Cu") (net 1 "GND"))
  )

  (footprint "Cap:C_0402" (layer "B.Cu") (at 27.2 15 0)
    (property "Reference" "C_NEAR")
    (pad "1" smd rect (at 0.5 0) (size 0.5 0.6) (layers "B.Cu") (net 2 "VBAT"))
    (pad "2" smd rect (at -0.5 0) (size 0.5 0.6) (layers "B.Cu") (net 1 "GND"))
  )

  (footprint "Audio:MIC" (layer "B.Cu") (at 10 30 0)
    (property "Reference" "MK_1")
    (pad "1" smd rect (at 0 0) (size 0.6 0.6) (layers "B.Cu") (net 6 "MIC1_P"))
    (pad "2" smd rect (at 1.5 0) (size 0.6 0.6) (layers "B.Cu") (net 7 "I2S_BCLK"))
  )

  (footprint "Panel:J_LCD" (layer "F.Cu") (at 30 4 0)
    (property "Reference" "J_LCD")
    (pad "1" smd rect (at 0 0) (size 0.4 0.8) (layers "F.Cu") (net 4 "DSI_D0_P"))
    (pad "2" smd rect (at 0.5 0) (size 0.4 0.8) (layers "F.Cu") (net 5 "DSI_D0_N"))
  )

  (segment (start 8.5 15) (end 28.5 15) (width 0.20) (layer "B.Cu") (net 2))
  (segment (start 8.5 15) (end 20.0 15) (width 0.20) (layer "B.Cu") (net 2))
)
"""


def test_pdn_resistance_thin_vs_wide_and_overlap_idempotence(tmp_path: Path):
    pcb_thin = tmp_path / "thin.kicad_pcb"
    pcb_thin.write_text(SAMPLE_PCB, encoding="utf-8")
    res_thin = solve_merged_2d_pdn(pcb_thin, "VBAT", {"J_BAT"}, {"U_CHG"}, grid_mm=0.05)
    # 20 mm of 0.20 mm 1 oz copper at 60 C (~0.55 mOhm/sq * 100 sq) ~= 50-60 mOhm, plus detected overlap!
    assert 40.0 <= res_thin["r_eq_mohm"] <= 70.0
    assert len(res_thin["collinear_overlaps"]) == 1

    # Removing the redundant overlapping 0.20 mm segment MUST yield the exact same merged resistance!
    no_dup_txt = SAMPLE_PCB.replace('  (segment (start 8.5 15) (end 20.0 15) (width 0.20) (layer "B.Cu") (net 2))\n', "")
    pcb_nodup = tmp_path / "nodup.kicad_pcb"
    pcb_nodup.write_text(no_dup_txt, encoding="utf-8")
    res_nodup = solve_merged_2d_pdn(pcb_nodup, "VBAT", {"J_BAT"}, {"U_CHG"}, grid_mm=0.05)
    assert abs(res_thin["r_eq_mohm"] - res_nodup["r_eq_mohm"]) < 0.05
    assert len(res_nodup["collinear_overlaps"]) == 0

    # Widening VBAT from 0.20 mm to 1.00 mm + parallel F.Cu trunk via dual vias drops resistance ~6-8x
    wide_extra = """
  (segment (start 8.5 15) (end 28.5 15) (width 1.00) (layer "B.Cu") (net 2))
  (segment (start 9.5 15) (end 27.5 15) (width 1.00) (layer "F.Cu") (net 2))
  (via (at 9.5 15) (size 0.5) (drill 0.3) (layers "F.Cu" "B.Cu") (net 2))
  (via (at 27.5 15) (size 0.5) (drill 0.3) (layers "F.Cu" "B.Cu") (net 2))
)"""
    pcb_wide = tmp_path / "wide.kicad_pcb"
    pcb_wide.write_text(no_dup_txt.rstrip().removesuffix(")") + wide_extra, encoding="utf-8")
    res_wide = solve_merged_2d_pdn(pcb_wide, "VBAT", {"J_BAT"}, {"U_CHG"}, grid_mm=0.05)
    assert res_wide["r_eq_mohm"] < res_thin["r_eq_mohm"] * 0.25


def test_eng_checks_catch_decap_thermal_plane_skew_hs_viainpad_and_viatouch(tmp_path: Path):
    extra = """
  (segment (start 10 20) (end 25 20) (width 0.15) (layer "In2.Cu") (net 3))
  (segment (start 30 13.5) (end 30 4) (width 0.10) (layer "F.Cu") (net 4))
  (segment (start 30.5 13.5) (end 34.5 13.5) (width 0.10) (layer "F.Cu") (net 5))
  (segment (start 34.5 13.5) (end 34.5 4) (width 0.10) (layer "F.Cu") (net 5))
  (segment (start 34.5 4) (end 30.5 4) (width 0.10) (layer "F.Cu") (net 5))
  (via (at 30.4 8.0) (size 0.5) (drill 0.3) (layers "F.Cu" "B.Cu") (net 3))
  (via (at 29.2 8.0) (size 0.5) (drill 0.3) (layers "F.Cu" "B.Cu") (net 1))
  (via (at 31.5 15.0) (size 0.5) (drill 0.3) (layers "F.Cu" "B.Cu") (net 3))
  (segment (start 29.0 8.0) (end 31.0 8.0) (width 0.12) (layer "B.Cu") (net 7))
)"""
    pcb_path = tmp_path / "faulty.kicad_pcb"
    pcb_path.write_text(SAMPLE_PCB.rstrip().removesuffix(")") + extra, encoding="utf-8")
    bg = read_board_geometry(pcb_path)

    # 1. Decap check: U_CHG.1 (VBAT) has C_NEAR within 1 mm (OK), U_CHG.2 (V3V3) only has C_FAR ~9.6 mm away (FAIL)
    caps = dict(check_decoupling_distances(bg, max_cap_mm=4.5))
    assert "cap U_CHG.2" in caps and "cap U_CHG.1" not in caps

    # 2. Thermal check: U_CHG pad 7 (1.8x1.8 GND EP) has 0 GND vias
    therm = dict(check_thermal_vias(bg, min_vias=2))
    assert "thermal U_CHG" in therm

    # 3. Solid reference plane cut check: 15 mm of V3V3 routed on In2.Cu
    pcuts = dict(check_plane_integrity(bg, ("In2.Cu",)))
    assert "plane_cut In2.Cu" in pcuts

    # 4. Diff-pair skew check: DSI_D0_N has an 8 mm detour vs DSI_D0_P
    skew = dict(check_diff_pair_skew(bg, max_skew_mm=0.25))
    assert "diff_skew DSI_D0_P/DSI_D0_N" in skew

    # 5. High-speed 0.85 mm 3h foreign via guard: V3V3 via at (30.4, 8.0) is 0.40 mm from DSI_D0_P (flagged),
    #    whereas GND stitching via at (29.2, 8.0) is exempt!
    hsv = dict(check_highspeed_via_guard(bg, min_clearance_mm=0.85))
    assert "hs_via_3h DSI_D0_P<->V3V3" in hsv
    assert all("GND" not in k for k in hsv)

    # 6. Open via in signal SMD pad: via at (31.5, 15.0) sits right inside U_CHG pad 2
    vip = dict(check_via_in_smd_pads(bg))
    assert "via_in_pad U_CHG.2" in vip

    # 7. Foreign track touching via: I2S_BCLK track crosses V3V3 via at (30.4, 8.0) and GND via at (29.2, 8.0)
    vt = dict(check_foreign_track_via_touches(bg))
    assert "via_touch I2S_BCLK<->V3V3" in vt

    # 8. Stale accept-list entry is also caught by `check_board`
    findings, _ = check_board(pcb_path, accept={"cap NONEXISTENT.1": "stale"})
    assert "cap NONEXISTENT.1" in dict(findings)


def test_detour_crosstalk_audit_and_opportunistic_track_widening(tmp_path: Path):
    extra = """
  (segment (start 29.5 16.5) (end 29.5 35.0) (width 0.10) (layer "B.Cu") (net 6))
  (segment (start 29.5 35.0) (end 10.0 35.0) (width 0.10) (layer "B.Cu") (net 6))
  (segment (start 10.0 35.0) (end 10.0 30.0) (width 0.10) (layer "B.Cu") (net 6))
  (segment (start 29.8 16.5) (end 29.8 34.0) (width 0.10) (layer "B.Cu") (net 7))
  (segment (start 11.5 30.0) (end 29.8 34.0) (width 0.10) (layer "B.Cu") (net 7))
  (segment (start 5.0 5.0) (end 20.0 5.0) (width 0.10) (layer "F.Cu") (net 3))
)"""
    pcb_path = tmp_path / "crosstalk.kicad_pcb"
    pcb_path.write_text(SAMPLE_PCB.rstrip().removesuffix(")") + extra, encoding="utf-8")
    bg = read_board_geometry(pcb_path)

    audit = audit_detours_and_crosstalk(bg, detour_ratio=1.5, min_excess_mm=8.0, coupling_gap_mm=0.45, max_parallel_mm=6.0)
    assert any("MIC1_P" in k for k, _ in audit["detour_findings"])
    assert any("MIC1_P<->I2S_BCLK" in k for k, _ in audit["crosstalk_findings"])

    # Track widening: isolated V3V3 0.10 mm track on F.Cu has plenty of room -> widens to 0.30 mm!
    plan = plan_track_widening(bg)
    f_v3v3_seg = next(s for s in bg.segments if s.layer == "F.Cu" and s.net == "V3V3")
    assert plan["upgrades"][f_v3v3_seg.idx] == 0.30

    out_pcb = tmp_path / "widened.kicad_pcb"
    apply_track_widening_to_pcb(pcb_path, out_pcb)
    bg2 = read_board_geometry(out_pcb)
    f_v3v3_after = next(s for s in bg2.segments if s.layer == "F.Cu" and s.net == "V3V3")
    assert abs(f_v3v3_after.width - 0.30) < 1e-4


def test_kicad10_two_token_net_sexpr_support(tmp_path: Path):
    """KiCad 10 omits numeric net IDs on pads/segments/vias, writing `(net "VBAT")` instead of `(net 2 "VBAT")`."""
    import re
    k10_txt = re.sub(r'\(net\s+\d+\s+("[^"]*")\)', r"(net \1)", SAMPLE_PCB)
    k10_txt = k10_txt.replace("(net 2)", '(net "VBAT")')
    pcb_k10 = tmp_path / "kicad10.kicad_pcb"
    pcb_k10.write_text(k10_txt, encoding="utf-8")
    res = solve_merged_2d_pdn(pcb_k10, "VBAT", {"J_BAT"}, {"U_CHG"}, grid_mm=0.05)
    assert 40.0 <= res["r_eq_mohm"] <= 70.0
    bg = read_board_geometry(pcb_k10)
    assert any(s.net == "VBAT" for s in bg.segments)

