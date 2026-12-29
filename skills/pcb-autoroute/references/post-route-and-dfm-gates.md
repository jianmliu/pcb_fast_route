# Post-Route Engineering, Signal-Integrity & JLCPCB DFM/SMT Gates

Passing KiCad DRC (`0 errors / 0 warnings / 0 unconnected`) is **necessary but never sufficient** for a working first-spin PCB. Across 150+ revisions of dense 4-layer mixed-signal handheld boards (`p4-q5-adapter`), every post-DRC hardware defect fell into one of the deterministic gates below — all automated in `pcb_fast_route.pdn_check`, `pcb_fast_route.eng_check`, and `pcb_fast_route.cpl_check`.

---

## 1. Beyond-DRC Electrical & Signal-Integrity Gates (`pdn_check.py` & `eng_check.py`)

### 1.1 Merged-2D-Copper DC PDN Resistance (`pdn_check.py`)
- **Failure pattern**: Autorouters close `VBAT`, `SYS`, `V5`, or `V3V3` using `0.10–0.20 mm` fallback segments when wide trunks hit a narrow gap (`165–194 mΩ` battery-to-charger resistance, causing premature charger voltage-drop cutoffs and >200 mV droop under Wi-Fi/speaker bursts) while DRC reports `0` errors.
- **Universal law**:
  - Union all same-layer segments, pads, and vias with `shapely.ops.unary_union` before 2D finite-difference Laplace solving ($G V = I$ at 60 °C copper, `35 µm` outer / `17.5 µm` inner) with **Z-segmented physical via barrels** (connecting only adjacent active layers in $Z$).
  - Target **`<= 40–60 mΩ`** on battery/charger/core supply trunks (`0.60–1.00 mm` outer-layer trunks + dual parallel vias at layer transitions for `>= 1 A` paths).
  - Never route `5 V` / `SYS` trunks on `In1.Cu` / `In2.Cu` ground reference layers.

### 1.2 Decoupling Loop Edge-to-Edge Distance (`check_decoupling_distances`)
- **Failure pattern**: Netlist is connected (`0` DRC), so an input/bypass capacitor (`C_BL_IN`, `C_3V3_OUT`, `C_CORE_100N`) drifts `6–9.5 mm` away from its regulator/IC supply pin, creating a large 1.2 MHz switching or RF radiated loop near analog microphones.
- **Universal law**: Measure **pad-edge-to-pad-edge** distance from every `U*` supply pin to the nearest ground-connected `C*` on the same rail; enforce **`<= 3.5–4.5 mm`** (`<= 2.0 mm` for switching regulator input/output caps).

### 1.3 Exposed-Pad Thermal & Ground Stitching Vias (`check_thermal_vias`)
- **Failure pattern**: QFN/DFN exposed pads connected only by a thin surface trace overheat or exhibit high ground inductance.
- **Universal law**: Every exposed thermal pad (`area >= 0.7 mm²` and `>= 4x` median pin area) must have **`>= 2–4` vias** of its own net inside or within `0.5 mm` of the pad edge — while **non-thermal SMD signal/module pads must have `0` open vias** (`check_via_in_smd_pads`), because open holes in signal pads wick solder paste away during reflow unless paid VIPPO/POFV is ordered.

### 1.4 Reference-Plane Integrity, 3h Antipad Guard & Diff-Pair Skew
- **Solid reference plane (`check_plane_integrity`)**: Keep **`0.0 mm`** of signal/power routing on dedicated ground plane `In2.Cu`. When routing 4-layer single-sided SMT boards (`Sig / GND / GND / Sig`), run `optimize_in1_layer()` after convergence so `In1.Cu` carries `< 1–7%` of total track length and stays continuous under all `F.Cu` high-speed interfaces.
- **Foreign-via 3h antipad guard (`check_highspeed_via_guard`)**: Every non-ground foreign via punches a ~`0.55 mm` antipad through `In1.Cu`/`In2.Cu`. Keep foreign vias **`>= 0.85 mm`** (`0.55 mm` antipad + `0.30 mm` $3h$ margin) away from `DSI`, `CSI`, `USB`, and `SDMMC` traces (`GND` stitching vias have zero antipad and are exempt).
- **Split-plane (`GND` / `AGND`) crossing discipline**: Digital buses (`I2S`) bridging digital and analog domains must cross the split **grouped together right over the `R_AGND` bridge**, never across an open `0.50 mm` isolation slot.
- **Intra-pair differential length matching (`check_diff_pair_skew`)**: Keep `|len(P) - len(N)| <= 0.15–0.25 mm` on MIPI DSI/CSI and `<= 1.0 mm` on USB 2.0 FS/HS.

### 1.5 Post-Route Detour Elimination & Analog/Clock Crosstalk (`audit_detours_and_crosstalk`)
- **Failure pattern**: Early rip-up laps push a net around a temporary congestion cluster; after neighbors settle, a `12 mm` path remains frozen at `50–80 mm` (`2x–10x` octile MST lower bound), or high-impedance microphone/bias/feedback traces (`MIC*`, `MK*_RF`, `ADC_MICBIAS*`, `AEC_*`, `LED_K`) run `< 0.45 mm` parallel to `I2S_BCLK`/`I2S_MCLK`/`I2C_SCL` for `15–28 mm`.
- **Universal law**:
  - Run `FastRouter.optimize_detours()` after `optimize_in1_layer()`, then audit every net's `(routed_mm + 2.5 * vias) / octile_mst_mm` ratio and Victim↔Aggressor parallel length within `0.45 mm`.

### 1.6 Opportunistic Post-Route Track Widening (`plan_track_widening` / `apply_track_widening_to_pcb`)
- **Failure pattern**: `0.100 mm` tracks satisfy `0.10 mm` KiCad DRC, **but trigger hundreds of JLCONE DFM warnings (`< 0.13 mm` / `< 0.105 mm`)** and add unnecessary resistance to secondary power branches.
- **Universal law**: After routing converges, greedily widen every `0.100 mm` segment to the widest of `(0.127, 0.115, 0.105) mm` (and power branches to `(0.30, 0.20, 0.15) mm`) that preserves full clearance to foreign tracks, vias, pads, and NPTH holes.

---

## 2. KiCad Silent Pitfalls

1. **Foreign-track-touches-via silent net merge (`check_foreign_track_via_touches`)**:
   - When scripted copper edits place a track touching a foreign via, **`pcbnew.BOARD.Save()` silently reassigns the track's net to the via's net**, causing KiCad DRC to report `0` shorts! Always run geometric `check_foreign_track_via_touches()` before saving/exporting.
2. **`pcbnew.BOARD.Save()` resets `.kicad_pro` custom design rules**:
   - Snapshot `.kicad_pro` bytes before calling `board.Save(dst)` and restore `.kicad_pro` immediately afterward.
3. **Stackup specification on 1.6 mm 4-layer JLC impedance boards**:
   - Specify **`JLC04161H-3313`** (`0.10 mm` 3313 prepreg -> outer-layer diff pairs ~`0.14/0.14 mm` for 90–100 Ω), **not `3313A`** or `7628`.

---

## 3. JLCPCB SMT, CPL, Connector, Drill & Silkscreen Gates (`cpl_check.py`)

1. **CPL Pin-1 Polarity Check Against EasyEDA Footprints (`verify_cpl_pins`)**:
   - **Critical trap**: Symmetric packages rotated 180° (`SOT-563`, `SOD-123FL`, `SOT-23`, `QFN-20`, `SON-8`) land squarely on pads, so **JLCONE SMT DFM reports `0 dangers` even when power and GND are reversed!** Even worse, `ES8156` and `ES8311` share the exact same `QFN-20 3x3mm` package yet differ by 90° in JLCPCB's reel orientation, and JLC `0603` LEDs number `1=Anode, 2=Cathode` (opposite to KiCad's `1=K, 2=A`).
   - **Universal law**: Fetch EasyEDA pad coordinates (`fetch_easyeda_pads`), transform by `(Mid X, Mid Y, Layer, Rotation)` (mirroring $X$ on `Bottom`), and assert every pin of every polarized part (`U_`, `D_`, `Q_`, `LED_`, `MK_`) lands on the board pad with the same pin number — **and test that adding `+180°` causes every polarized part to fail!**
2. **BOM ↔ CPL 1:1 Parity & Zero DNP Leak (`verify_bom_cpl_parity`)**:
   - Strip all `DNP`, `TestPoint_NoPart` (`TP_*`), and `Consigned_HandSolder` parts from `*-BOM-SMT.xlsx` and `*-CPL-SMT.xlsx`, and assert every copy (`CSV`, `XLSX`, `Gerber.zip`, release `ZIP`) matches identically.
3. **Edge-Connector Outward Mouth Check (`verify_edge_connectors_face_outward`)**:
   - CPL pin-1 checks verify that the physical part matches the PCB footprint — they **cannot** catch a PCB footprint drawn 180° backward with its cable mouth facing into the board (`J_KEY` on TINY Rev4–Rev8)! Always verify side-entry connectors within `6–7 mm` of a board edge have their front mounting/mouth side closer to the board edge than their rear signal-pin row.
4. **Separate `PTH.drl` and `NPTH.drl` Excellon Files (`verify_separate_drill_files`)**:
   - Always export drills with `--excellon-separate-th` (`*-PTH.drl` + `*-NPTH.drl`). Merged `.drl` files risk plating MEMS microphone acoustic holes (`Ø0.50 mm`), USB/switch/jack plastic locator holes, and M2 mounting holes.
5. **QFN Exposed-Pad Windowed Stencil Paste (~75–80%)**:
   - Keep segmented/windowed `F.Paste`/`B.Paste` apertures (~78–80% coverage) on QFN thermal pads; do **not** enlarge to 90–100% just to silence JLCONE's paste-ratio info warning (excess solder floats the QFN off its perimeter pins).
6. **Silkscreen-to-Hole Clearance (`check_silkscreen_clear_of_holes`)**:
   - Keep all silkscreen text/outlines **`>= 0.18 mm`** clear of via/pad drill holes, strip unnecessary `0402` body outlines, delete stale opposite-side silkscreen on single-sided boards, and keep the board title inside `Edge.Cuts`.
