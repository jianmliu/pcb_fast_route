"""Unit tests for `cpl_check.py` (JLCPCB CPL polarity, BOM parity, connector mouth, separate drills, silkscreen)."""
import zipfile
from pathlib import Path

from pcb_fast_route.cpl_check import (
    check_silkscreen_clear_of_holes,
    verify_bom_cpl_parity,
    verify_chip_orientations,
    verify_cpl_pins,
    verify_edge_connectors_face_outward,
    verify_separate_drill_files,
)
from pcb_fast_route.eng_check import read_board_geometry

CPL_TEST_PCB = """(kicad_pcb (version 20240108) (generator "test")
  (net 0 "")
  (net 1 "GND")
  (net 2 "V5")
  (net 3 "V5_TINY")
  (net 4 "LED_A")
  (gr_rect (start 0 0) (end 76 92) (layer "Edge.Cuts") (width 0.1))
  (gr_text "BOARD TITLE ON VIA" (at 20 20) (layer "F.SilkS") (effects (font (size 1.0 1.0))))
  (gr_text "OUTSIDE TITLE" (at 80 5) (layer "F.SilkS") (effects (font (size 1.0 1.0))))
  (via (at 20 20) (size 0.5) (drill 0.3) (layers "F.Cu" "B.Cu") (net 1))

  (footprint "Diode_SMD:D_SOD-123F" (layer "B.Cu") (at 62.5 78.5 0)
    (property "Reference" "D_5V_TINY")
    (pad "1" smd rect (at 1.4 0) (size 0.9 1.2) (layers "B.Cu") (net 3 "V5_TINY"))
    (pad "2" smd rect (at -1.4 0) (size 0.9 1.2) (layers "B.Cu") (net 2 "V5"))
  )

  (footprint "LED_SMD:LED_0603" (layer "B.Cu") (at 10 40 0)
    (property "Reference" "LED_CHG")
    (pad "1" smd rect (at 0.75 0) (size 0.8 0.8) (layers "B.Cu") (net 1 "GND"))
    (pad "2" smd rect (at -0.75 0) (size 0.8 0.8) (layers "B.Cu") (net 4 "LED_A"))
  )

  (footprint "Resistor_SMD:R_0402" (layer "B.Cu") (at 30 30 0)
    (property "Reference" "R_HORIZ")
    (pad "1" smd rect (at -0.5 0) (size 0.5 0.6) (layers "B.Cu") (net 1 "GND"))
    (pad "2" smd rect (at 0.5 0) (size 0.5 0.6) (layers "B.Cu") (net 2 "V5"))
  )

  (footprint "Connector_JST:SM08B" (layer "B.Cu") (at 34.5 89.8 0)
    (property "Reference" "J_KEY_BAD")
    (pad "1" smd rect (at -3.5 2.0) (size 0.6 1.3) (layers "B.Cu") (net 2 "V5"))
    (pad "8" smd rect (at 3.5 2.0) (size 0.6 1.3) (layers "B.Cu") (net 1 "GND"))
    (pad "MP" smd rect (at -4.8 -1.875) (size 1.2 1.8) (layers "B.Cu") (net 1 "GND"))
    (pad "MP" smd rect (at 4.8 -1.875) (size 1.2 1.8) (layers "B.Cu") (net 1 "GND"))
  )

  (footprint "Connector_JST:SM08B" (layer "B.Cu") (at 50.0 89.8 180)
    (property "Reference" "J_KEY_OK")
    (pad "1" smd rect (at -3.5 2.0 180) (size 0.6 1.3) (layers "B.Cu") (net 2 "V5"))
    (pad "8" smd rect (at 3.5 2.0 180) (size 0.6 1.3) (layers "B.Cu") (net 1 "GND"))
    (pad "MP" smd rect (at -4.8 -1.875 180) (size 1.2 1.8) (layers "B.Cu") (net 1 "GND"))
    (pad "MP" smd rect (at 4.8 -1.875 180) (size 1.2 1.8) (layers "B.Cu") (net 1 "GND"))
  )
)
"""


def test_cpl_pin1_polarity_and_180deg_flip_detection(tmp_path: Path):
    pcb = tmp_path / "cpl.kicad_pcb"
    pcb.write_text(CPL_TEST_PCB, encoding="utf-8")
    bg = read_board_geometry(pcb)

    jlc_db = {
        "C5189742": [["1", -1.55, 0.0], ["2", 1.55, 0.0]],  # ROHM RBR3MM40ATR: 1=K, 2=A
        "C2286": [["1", 0.75, 0.0], ["2", -0.75, 0.0]],     # JLC red LED: 1=A, 2=K (swapped vs KiCad!)
    }
    bom = [
        {"Designator": "D_5V_TINY", "LCSC Part #": "C5189742", "Assembly_Class": "SMT"},
        {"Designator": "LED_CHG", "LCSC Part #": "C2286", "Assembly_Class": "SMT"},
        {"Designator": "R_HORIZ", "LCSC Part #": "C25744", "Assembly_Class": "SMT"},
    ]
    cpl_good = [
        {"Designator": "D_5V_TINY", "Mid X": "62.5mm", "Mid Y": "-78.5mm", "Layer": "Bottom", "Rotation": "0.0", "Assembly_Class": "SMT"},
        {"Designator": "LED_CHG", "Mid X": "10.0mm", "Mid Y": "-40.0mm", "Layer": "Bottom", "Rotation": "0.0", "Assembly_Class": "SMT"},
        {"Designator": "R_HORIZ", "Mid X": "30.0mm", "Mid Y": "-30.0mm", "Layer": "Bottom", "Rotation": "180.0", "Assembly_Class": "SMT"},
    ]
    assert verify_cpl_pins(bg, bom, cpl_good, jlc_db) == {}
    assert verify_chip_orientations(bg, cpl_good) == []
    assert verify_bom_cpl_parity(bom, cpl_good) == []

    # Flipping D_5V_TINY by 180 deg lands squarely on pads (JLCONE would say 0 dangers!) -> caught immediately!
    cpl_flipped = [dict(cpl_good[0], Rotation="180.0"), cpl_good[1], dict(cpl_good[2], Rotation="90.0")]
    errs = verify_cpl_pins(bg, bom, cpl_flipped, jlc_db)
    assert "D_5V_TINY" in errs and "LED_CHG" not in errs
    assert len(verify_chip_orientations(bg, cpl_flipped)) == 1

    # Leaking a DNP or TP_ part into SMT tables is caught
    parity_errs = verify_bom_cpl_parity(
        bom + [{"Designator": "R_TS,TP_5V", "LCSC Part #": "", "Assembly_Class": "SMT"}],
        cpl_good,
        dnp_refs={"R_TS"},
    )
    assert any("DNP" in e for e in parity_errs)
    assert any("test points" in e for e in parity_errs)


def test_edge_connector_inward_mouth_and_silkscreen_on_hole(tmp_path: Path):
    pcb = tmp_path / "conn.kicad_pcb"
    pcb.write_text(CPL_TEST_PCB, encoding="utf-8")
    bg = read_board_geometry(pcb)

    # J_KEY_BAD (Rev4..Rev8 bug): signal pins at y=91.8, mounting/mouth tabs at y=87.925 (facing INWARD!)
    # J_KEY_OK  (Rev9 fix):      signal pins at y=87.8, mounting/mouth tabs at y=91.675 (facing OUTWARD!)
    inward = dict(verify_edge_connectors_face_outward(bg))
    assert "connector_inward J_KEY_BAD" in inward
    assert "connector_inward J_KEY_OK" not in inward

    silk = dict(check_silkscreen_clear_of_holes(bg, min_hole_gap_mm=0.18))
    assert "silk_on_hole BOARD TITLE ON VIA" in silk
    assert "silk_outside OUTSIDE TITLE" in silk


def test_separate_pth_npth_drill_verification(tmp_path: Path):
    # 1. Merged single .drl file -> rejected
    bad_zip = tmp_path / "merged.zip"
    with zipfile.ZipFile(bad_zip, "w") as z:
        z.writestr("board.drl", "M48\nT1C0.300\n%\nT1\nX10.0Y-10.0\nM30\n")
    errs = verify_separate_drill_files(bad_zip)
    assert any("Merged Excellon" in e for e in errs)

    # 2. Clean separate PTH + NPTH -> passes; co-located hole across PTH & NPTH -> rejected
    pth_txt = "M48\n; #@! TF.FileFunction,Plated,1,4,PTH\nT1C0.300\n%\nT1\nX10.0Y-10.0\nM30\n"
    npth_ok = "M48\n; #@! TF.FileFunction,NonPlated,1,4,NPTH\nT1C0.500\n%\nT1\nX40.0Y-85.5\nM30\n"
    good_zip = tmp_path / "clean.zip"
    with zipfile.ZipFile(good_zip, "w") as z:
        z.writestr("gerbers/board-PTH.drl", pth_txt)
        z.writestr("gerbers/board-NPTH.drl", npth_ok)
    assert verify_separate_drill_files(good_zip) == []

    coloc_zip = tmp_path / "coloc.zip"
    with zipfile.ZipFile(coloc_zip, "w") as z:
        z.writestr("board-PTH.drl", pth_txt)
        z.writestr("board-NPTH.drl", npth_ok.replace("X40.0Y-85.5", "X10.0Y-10.0"))
    assert any("Co-located drill" in e for e in verify_separate_drill_files(coloc_zip))
