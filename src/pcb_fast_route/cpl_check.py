"""JLCPCB SMT placement (CPL/BOM), EasyEDA pin-1 polarity, edge-connector mouth, drill, and silkscreen gates.

Prevents the exact manufacturing/assembly defects discovered across 9+ board revisions before fab upload:
  1. `verify_cpl_pins`                  -- Maps JLCPCB/EasyEDA footprint pads onto `.kicad_pcb` using CPL
                                           `(Mid X, Mid Y, Layer, Rotation)` (including Bottom X-mirroring and LED
                                           K/A pin remapping) to catch 180-deg symmetric polarity flips (`U_5V`,
                                           `D_VBUS`, `Q_BL`, `ES8156`) that JLCONE SMT DFM reports as `0 dangers`!
  2. `verify_chip_orientations`         -- Ensures 2-pin `R_`/`C_` chip rotations match pad major axes.
  3. `verify_bom_cpl_parity`            -- Enforces 1:1 SMT BOM <-> SMT CPL designator parity and zero leaked DNP,
                                           TestPoint, or Consigned/HandSolder items.
  4. `verify_edge_connectors_face_outward` -- Detects 180-deg schematic/footprint drawing inversions where an edge
                                           socket's plug mouth faces inward into the board instead of outward!
  5. `verify_separate_drill_files`      -- Enforces separate `*-PTH.drl` (Plated) and `*-NPTH.drl` (NonPlated)
                                           Excellon drill files so mic acoustic ports and locator holes are never plated.
  6. `check_silkscreen_clear_of_holes`  -- Ensures silkscreen text/lines stay >= `0.18 mm` off via/pad drill holes
                                           and inside the `Edge.Cuts` board outline.
"""
from __future__ import annotations

import csv
import io
import json
import math
import re
import urllib.request
import zipfile
from pathlib import Path

from shapely.geometry import Point

from .eng_check import BoardGeometry, read_board_geometry

EASYEDA_API_URL = "https://easyeda.com/api/products/%s/components?version=6.4.19.5"

# Known JLCPCB/EasyEDA footprints whose pin numbers are swapped relative to KiCad standard libraries
# (e.g. JLC 0603 LEDs use 1=Anode, 2=Cathode; KiCad LED_SMD uses 1=K, 2=A).
DEFAULT_PIN_NAMES: dict[str, dict[str, str]] = {
    "C2286": {"1": "2", "2": "1"},
    "C2287": {"1": "2", "2": "1"},
}

DEFAULT_TOLERANCES: dict[str, float] = {
    "C51928209": 0.95,  # Bottom-port MEMS mic: circular ground ring pad 3 sampled at different point
}

POLARISED_PREFIXES = ("U_", "D_", "Q_", "LED_", "MK_", "J_", "SW_")


def pads_of_easyeda(part_result: dict) -> list[list]:
    """Extract `[[pin_number, dx_mm, dy_mm], ...]` (y up, relative to EasyEDA origin) from EasyEDA component JSON."""
    d = part_result["packageDetail"]["dataStr"]
    ox, oy = float(d["head"]["x"]), float(d["head"]["y"])
    rows = (s.split("~") for s in d["shape"] if s.startswith("PAD~"))
    return [
        [r[8], round((float(r[2]) - ox) * 0.254, 3), round((oy - float(r[3])) * 0.254, 3)]
        for r in rows
    ]


def fetch_easyeda_pads(lcsc_codes: list[str], timeout: float = 15.0) -> dict[str, list[list]]:
    """Fetch EasyEDA footprint pad tables over HTTPS for one or more LCSC part codes (`Cxxxx`)."""
    out = {}
    for code in lcsc_codes:
        req = urllib.request.Request(
            EASYEDA_API_URL % code,
            headers={"User-Agent": "curl/8.4.0", "Accept": "application/json"},
        )
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            payload = json.loads(resp.read().decode("utf-8"))
        out[code] = pads_of_easyeda(payload["result"])
    return out


def board_pads_yup(board: BoardGeometry) -> dict[str, list[tuple[str, float, float]]]:
    """Return `{ref: [(pin_num, x_mm, -y_mm), ...]}` in JLCPCB CPL coordinate convention (`y` up = `-y_kicad`)."""
    out: dict[str, list[tuple[str, float, float]]] = {}
    for ref, pads in board.parts.items():
        out[ref] = [(p.num, p.x, -p.y) for p in pads if p.num]
    return out


def wrong_pins(
    jlc_pads: list[list],
    mid_x: float,
    mid_y: float,
    rotation_deg: float,
    is_bottom: bool,
    board_pads: list[tuple[str, float, float]],
    pin_names: dict[str, str] | None = None,
    tol_mm: float = 0.40,
) -> list[str]:
    """Transform `jlc_pads` by `(mid_x, mid_y, rotation_deg, is_bottom)` and check every pin lands on same-numbered pad."""
    if not board_pads:
        return ["component has no numbered pads on board"]
    names = pin_names or {}
    a = math.radians(rotation_deg)
    side = -1.0 if is_bottom else 1.0
    ca, sa = math.cos(a), math.sin(a)
    bad = []
    for pin, px, py in jlc_pads:
        pin_s = str(pin)
        if not pin_s:
            continue
        u = mid_x + side * (float(px) * ca - float(py) * sa)
        v = mid_y + float(px) * sa + float(py) * ca
        ours, bx, by = min(board_pads, key=lambda p: math.hypot(p[1] - u, p[2] - v))
        gap = math.hypot(bx - u, by - v)
        if gap > tol_mm:
            bad.append(f"pin {pin_s} is {gap:.2f} mm from nearest pad {ours}")
        elif names.get(pin_s, pin_s) != ours:
            bad.append(f"pin {pin_s} landed on pad {ours}")
    return bad


def _parse_mm(val: str | float) -> float:
    if isinstance(val, (int, float)):
        return float(val)
    return float(str(val).strip().lower().removesuffix("mm").strip())


def parse_csv_rows(csv_text_or_path: str | Path) -> list[dict[str, str]]:
    if isinstance(csv_text_or_path, Path) or (isinstance(csv_text_or_path, str) and "\n" not in csv_text_or_path and Path(csv_text_or_path).exists()):
        txt = Path(csv_text_or_path).read_text(encoding="utf-8")
    else:
        txt = str(csv_text_or_path)
    return list(csv.DictReader(io.StringIO(txt.lstrip("\ufeff"))))


def verify_cpl_pins(
    board: BoardGeometry,
    bom_rows: list[dict[str, str]],
    cpl_rows: list[dict[str, str]],
    jlc_pins_db: dict[str, list[list]],
    pin_name_map: dict[str, dict[str, str]] | None = None,
    tolerances: dict[str, float] | None = None,
    polarised_prefixes: tuple[str, ...] = ("U_", "D_", "Q_", "LED_", "MK_"),
    pending_lcsc: set[str] | None = None,
) -> dict[str, list[str]]:
    """Verify every pin of every polarized SMT component in `cpl_rows` lands on its matching board pad."""
    pnames = dict(DEFAULT_PIN_NAMES)
    if pin_name_map:
        pnames.update(pin_name_map)
    tols = dict(DEFAULT_TOLERANCES)
    if tolerances:
        tols.update(tolerances)
    pending = set(pending_lcsc or ())

    ref_to_lcsc: dict[str, str] = {}
    for b in bom_rows:
        desig_key = next((k for k in b if "designator" in k.lower()), "Designator")
        lcsc_key = next((k for k in b if "lcsc" in k.lower() or "part" in k.lower()), "LCSC Part #")
        code = str(b.get(lcsc_key, "")).strip()
        for r in str(b.get(desig_key, "")).split(","):
            r = r.strip()
            if r:
                ref_to_lcsc[r] = code

    pads_map = board_pads_yup(board)
    problems: dict[str, list[str]] = {}
    for row in cpl_rows:
        cls = row.get("Assembly_Class", "SMT").strip()
        if cls not in ("SMT", "SMT_GlobalSourcing", ""):
            continue
        ref = row["Designator"].strip()
        if not ref.startswith(polarised_prefixes):
            continue
        code = ref_to_lcsc.get(ref, "")
        if code in pending:
            continue
        if not code or code not in jlc_pins_db:
            problems[ref] = [f"LCSC {code or '<missing>'} not in jlc_pins_db"]
            continue
        errs = wrong_pins(
            jlc_pins_db[code],
            _parse_mm(row["Mid X"]),
            _parse_mm(row["Mid Y"]),
            float(row["Rotation"]),
            row["Layer"].strip().lower() == "bottom",
            pads_map.get(ref, []),
            pin_names=pnames.get(code),
            tol_mm=tols.get(code, 0.40),
        )
        if errs:
            problems[ref] = errs
    return problems


def verify_chip_orientations(board: BoardGeometry, cpl_rows: list[dict[str, str]]) -> list[tuple[str, str]]:
    """Verify 2-pin `R_`/`C_` chip components align with their 2-pad axis (JLC 0 deg = pads side-by-side in X)."""
    pads_map = board_pads_yup(board)
    bad = []
    for row in cpl_rows:
        ref = row["Designator"].strip()
        if not ref.startswith(("R_", "C_")):
            continue
        rpads = pads_map.get(ref, [])
        if len(rpads) != 2:
            continue
        (_, x0, y0), (_, x1, y1) = rpads
        horiz_pads = abs(x1 - x0) > abs(y1 - y0)
        horiz_rot = (round(float(row["Rotation"])) % 180) == 0
        if horiz_pads != horiz_rot:
            bad.append((ref, f"2-pin axis is {'horizontal' if horiz_pads else 'vertical'} but CPL Rotation={row['Rotation']}"))
    return bad


def verify_bom_cpl_parity(
    bom_rows: list[dict[str, str]],
    cpl_rows: list[dict[str, str]],
    dnp_refs: set[str] | None = None,
) -> list[str]:
    """Check 1:1 designator parity between SMT BOM and SMT CPL, zero duplicates, and zero leaked DNP/TP parts."""
    dnp = set(dnp_refs or ())
    errors = []
    bom_refs: set[str] = set()
    for b in bom_rows:
        cls = b.get("Assembly_Class", "SMT").strip()
        if cls not in ("SMT", "SMT_GlobalSourcing", ""):
            continue
        desig_key = next((k for k in b if "designator" in k.lower()), "Designator")
        lcsc_key = next((k for k in b if "lcsc" in k.lower() or "part" in k.lower()), "LCSC Part #")
        code = str(b.get(lcsc_key, "")).strip()
        refs = [r.strip() for r in str(b.get(desig_key, "")).split(",") if r.strip()]
        if not code.startswith("C"):
            errors.append(f"BOM row {refs[:3]} missing valid LCSC C-code: {code!r}")
        for r in refs:
            if r in bom_refs:
                errors.append(f"Duplicate designator in SMT BOM: {r}")
            bom_refs.add(r)

    cpl_refs: set[str] = set()
    for c in cpl_rows:
        cls = c.get("Assembly_Class", "SMT").strip()
        if cls not in ("SMT", "SMT_GlobalSourcing", ""):
            continue
        r = c["Designator"].strip()
        if r in cpl_refs:
            errors.append(f"Duplicate designator in SMT CPL: {r}")
        cpl_refs.add(r)

    if bom_refs - cpl_refs:
        errors.append(f"In SMT BOM but missing from SMT CPL: {sorted(bom_refs - cpl_refs)}")
    if cpl_refs - bom_refs:
        errors.append(f"In SMT CPL but missing from SMT BOM: {sorted(cpl_refs - bom_refs)}")

    leaked_dnp = (bom_refs | cpl_refs) & dnp
    if leaked_dnp:
        errors.append(f"DNP parts leaked into SMT tables: {sorted(leaked_dnp)}")
    leaked_tp = sorted(r for r in (bom_refs | cpl_refs) if r.startswith("TP_"))
    if leaked_tp:
        errors.append(f"Bare test points leaked into SMT tables: {leaked_tp}")
    return errors


def verify_edge_connectors_face_outward(
    board: BoardGeometry,
    connector_refs: list[str] | None = None,
    edge_band_mm: float = 7.0,
) -> list[tuple[str, str]]:
    """Detect 180-deg inverted side-entry connectors whose mating mouth faces inward instead of toward the board edge.

    Side-entry SMD connectors (JST-SH, USB-C, FPC, side tactile switches) have numbered signal/contact pads on the
    back (inner) side and mechanical mounting tabs (`MP`, `SH`, `S*`, or footprint origin/body front) toward the
    mating mouth! Specifically, on JST-SH (`SM04B/SM08B/SM10B-SRSS-TB`), USB-C (`TYPE-C-31-M-12`), and horizontal
    Molex PicoBlade / FPC receptacles:
      - Numbered signal pins (`1..N`) sit at the REAR (cable-tail / PCB-interior side),
      - Mechanical mounting pads (`MP`, `S1`, `SH`, `0`, or unnumbered/shield pads) sit on the FRONT (mating mouth side)!
    Therefore, relative to the nearest board edge, the mounting/shield pads MUST be closer to (or overhanging) the
    board edge than the rear signal-pin row! When a connector is drawn 180-deg backward (like `J_KEY` in TINY Rev4-Rev8),
    its signal pins sit closer to the board edge and its mounting tabs sit deeper inside the board.
    """
    if board.outline is None:
        return []
    bx0, by0, bx1, by1 = board.outline.bounds
    refs = connector_refs or [
        r for r in sorted(board.parts)
        if r.startswith(("J_", "SW_"))
    ]
    findings = []
    for ref in refs:
        pads = board.parts.get(ref, [])
        if len(pads) < 3:
            continue
        sig_pads = [p for p in pads if p.num.isdigit() and int(p.num) > 0]
        mnt_pads = [p for p in pads if not p.num.isdigit() or p.num == "0"]
        if not sig_pads or not mnt_pads:
            continue
        fx, fy, *_ = board.footprints[ref]
        # Determine nearest board edge
        dists = [
            ("left", abs(fx - bx0), (-1.0, 0.0)),
            ("right", abs(bx1 - fx), (1.0, 0.0)),
            ("top", abs(fy - by0), (0.0, -1.0)),
            ("bottom", abs(by1 - fy), (0.0, 1.0)),
        ]
        edge_name, edge_dist, (nx, ny) = min(dists, key=lambda t: t[1])
        if edge_dist > edge_band_mm:
            continue  # internal board-to-board / mezzanine socket, not an edge port
        sig_cx = sum(p.x for p in sig_pads) / len(sig_pads)
        sig_cy = sum(p.y for p in sig_pads) / len(sig_pads)
        mnt_cx = sum(p.x for p in mnt_pads) / len(mnt_pads)
        mnt_cy = sum(p.y for p in mnt_pads) / len(mnt_pads)
        # Projection along outward normal `n` of nearest edge: mounting/mouth side should exceed signal-pin rear row
        mouth_proj = (mnt_cx - sig_cx) * nx + (mnt_cy - sig_cy) * ny
        if mouth_proj < -0.25:
            findings.append((
                f"connector_inward {ref}",
                f"near {edge_name} edge (d={edge_dist:.1f} mm) but mouth/mounting pads face inward (proj={mouth_proj:.2f} mm)",
            ))
    return findings


def _parse_excellon_holes(drl_text: str) -> tuple[str, list[tuple[float, float, float]]]:
    """Return `(file_function, [(x_mm, y_mm, diameter_mm), ...])` from an Excellon `.drl` file."""
    func = ""
    tools: dict[str, float] = {}
    cur_tool = ""
    holes: list[tuple[float, float, float]] = []
    for raw in drl_text.splitlines():
        line = raw.strip()
        if "TF.FileFunction," in line:
            func = line.split("TF.FileFunction,", 1)[1].strip()
        m_t = re.match(r"^(T\d+)C([0-9.]+)", line)
        if m_t:
            tools[m_t.group(1)] = float(m_t.group(2))
            continue
        if re.match(r"^T\d+$", line) and line != "T0":
            cur_tool = line
            continue
        m_xy = re.match(r"^X([-+0-9.]+)Y([-+0-9.]+)$", line)
        if m_xy and cur_tool in tools:
            holes.append((float(m_xy.group(1)), float(m_xy.group(2)), tools[cur_tool]))
    return func, holes


def verify_separate_drill_files(dir_or_zip: str | Path) -> list[str]:
    """Verify a fabrication folder or Gerber ZIP separates `*-PTH.drl` and `*-NPTH.drl` with zero co-located drills."""
    p = Path(dir_or_zip)
    drl_files: dict[str, str] = {}
    if p.is_file() and p.suffix.lower() == ".zip":
        with zipfile.ZipFile(p) as z:
            for n in z.namelist():
                if n.lower().endswith(".drl"):
                    drl_files[Path(n).name] = z.read(n).decode("utf-8", "ignore")
    elif p.is_dir():
        for f in sorted(p.rglob("*.drl")):
            drl_files[f.name] = f.read_text(encoding="utf-8", errors="ignore")
    else:
        return [f"Not a directory or .zip: {p}"]

    errors = []
    pth = [k for k in drl_files if k.endswith("-PTH.drl") or k == "PTH.drl"]
    npth = [k for k in drl_files if k.endswith("-NPTH.drl") or k == "NPTH.drl"]
    merged = [k for k in drl_files if k not in pth and k not in npth]
    if merged and not (pth and npth):
        errors.append(f"Merged Excellon drill file(s) {merged} without separate *-PTH.drl and *-NPTH.drl (risks plating NPTH ports!)")
    if not pth:
        errors.append("Missing *-PTH.drl Excellon drill file")
    if not npth:
        errors.append("Missing *-NPTH.drl Excellon drill file")

    seen_xy: dict[tuple[float, float], str] = {}
    for name in pth + npth:
        func, holes = _parse_excellon_holes(drl_files[name])
        if name in pth and func and "NonPlated" in func:
            errors.append(f"{name} header declares NonPlated ({func})")
        if name in npth and func and ("Plated" in func and "NonPlated" not in func):
            errors.append(f"{name} header declares Plated ({func})")
        for x, y, d in holes:
            key = (round(x, 3), round(y, 3))
            if key in seen_xy:
                errors.append(f"Co-located drill at {key} in {name} and {seen_xy[key]}")
            seen_xy[key] = f"{name}(d={d})"
    return errors


def check_silkscreen_clear_of_holes(
    board: BoardGeometry,
    min_hole_gap_mm: float = 0.18,
) -> list[tuple[str, str]]:
    """Flag silkscreen items within `min_hole_gap_mm` of any via/pad drill hole or outside `Edge.Cuts`."""
    holes: list[tuple[float, float, float]] = [(v.x, v.y, v.drill / 2.0) for v in board.vias if v.drill > 0]
    for pads in board.parts.values():
        for p in pads:
            if p.drill > 0:
                holes.append((p.x, p.y, p.drill / 2.0))

    findings = []
    for idx, item in enumerate(board.silk_items):
        tag = item.ref or item.label or f"{item.layer}#{idx}"
        if board.outline is not None and not board.outline.buffer(0.05).contains(item.geom):
            findings.append((f"silk_outside {tag}", f"{item.layer} {item.kind} {item.label!r} extends outside Edge.Cuts"))
        for hx, hy, hr in holes:
            gap = item.geom.distance(Point(hx, hy)) - hr
            if gap < min_hole_gap_mm:
                findings.append((
                    f"silk_on_hole {tag}",
                    f"{item.layer} {item.kind} {item.label!r} is {gap:.3f} mm from drill at ({hx:.2f}, {hy:.2f}) (need >= {min_hole_gap_mm} mm)",
                ))
                break
    return findings
