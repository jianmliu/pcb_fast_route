---
name: pcb-autoroute
description: End-to-end 4-layer PCB placement optimization, C-accelerated 45-degree Grid A* autorouting, post-route 2D-Laplace PDN/SI/detour/crosstalk engineering verification, repairs of signal and supply faults, droop simulation, opportunistic DFM track widening, and JLCPCB SMT/CPL/drill sign-off. Use when placing, autorouting, post-processing, or auditing dense KiCad or EasyEDA Pro PCBs to 0 unrouted nets, 0 DRC errors, 0 silent SI/PDN flaws, and 0 JLCPCB assembly hazards.
---

# PCB Placement, C-Accelerated Autorouting & Post-Route Engineering/DFM Skill

Drive dense 4-layer KiCad boards (`JLC04161H-3313` / `JLC04121H-3313`) not only to **0 unrouted nets, 0 KiCad DRC errors, 0 unconnected items, and 0 SMD via-in-pad violations**, but also through **post-route electrical/SI engineering checks (`pdn_check`, `eng_check`) and JLCPCB SMT/CPL/drill manufacturing sign-off (`cpl_check`)**.

## Core Principles

1. **Physics & Channel Conservation First**:
   - Check package pitch + via geometry before tuning heuristics: a 104-pin `0.35 mm`-pitch bare-chip QFN without via-in-pad hits a physical ~21–24 net escape floor on 4 layers, whereas castellated modules or `>= 0.40 mm`-pitch QFNs converge cleanly to **0 / 0** in 2–3 minutes once corridors are open.
2. **Use JLC No-Fee `0.50 / 0.30 mm` Vias & `JLC04161H-3313` Stackup**:
   - Any via drill `< 0.30 mm` (`0.20` / `0.25 mm`) triggers JLC's high-precision surcharge (+\$38 on 5 pcs).
   - `0.45 / 0.30 mm` vias only leave a `0.075 mm` annular ring -> `hole_clearance` violations (`0.075 + 0.10 = 0.175 < 0.20 mm`).
   - **`0.50 / 0.30 mm`** vias stay in JLC's no-fee `0.30 mm` drill class with a `0.10 mm` annular ring (`0.20 mm` exact `hole_clearance`). On `1.6 mm` 4-layer impedance boards, specify **`JLC04161H-3313`** (not `3313A`).
3. **Zero Open Vias in SMD Signal Pads (`m = VIA_D / 2 + 0.10`)**:
   - Open holes in non-thermal SMD signal/module pads wick solder away during reflow unless paid VIPPO/POFV is ordered. Keep routed via centers `>= VIA_D / 2 + 0.10 mm` outside all SMD pads (exempting only QFN exposed thermal pads).
4. **Grid Stamp/Unstamp Symmetry & Plane Protection in Rip-Up**:
   - Every track segment and off-grid endpoint snap stub written during `_add_path()` must be stamped (`+1`) identically to `_stamp_net(-1)` so rip-up rollbacks never underflow overlapping multi-net clearance halos.
   - Pre-tapped `PLANES` nets (`GND`, `AGND`) must never enter `_find_blockers()` or ordinary web `route_net()`.
5. **KiCad DRC `0/0/0` Is Necessary, Never Sufficient**:
   - Boards with `0` DRC errors routinely fail on `150–200 mΩ` thin supply feeds, `7–9 mm` decoupling loops, `In2.Cu` ground-plane cuts, analog/clock parallel crosstalk, `0.100 mm` JLC DFM warnings, 180°-flipped symmetric CPL parts, inward-facing edge connectors, or merged `PTH`/`NPTH` drill files. Always run Phase 3 & Phase 4 gates before generating order archives.

## Start Here
`python -m pcb_fast_route.flow init|run|check` does the work in the order that holds for every board, KiCad or EasyEDA Pro, and checks after each step: **1 owners and placement, 2 supplies, 3 fast pairs, 4 quiet lines, 5 slow lines in bundles, 6 everything once more.** Do not write a router or a checker before you have looked at it and at the tools it calls.
- **A board made from a proven one keeps its core.** Name the older board and the parts or nets to keep in `"core"`; they come over with their copper, locked, and only the rest is routed. Do not place or route them anew. Read the `core` lines at the end: length and vias, old against new.
- A part's owner comes from the schematic or its name, never from where it stands. State the ones it lists as unknown; do not guess them.
- Report numbers (pair length, supply loss), not "connected". N clashes left means that nothing is settled.
- If a step does not pass: owners and placement first, then move a chip, then the board's size.
- **A dense board may not come out whole.** On a 323-part 4-layer board with parts that the owner step had refused (run on with `--keep-going`), about 30 of 212 nets were still open at the end. Correct the placement first, and never read `--keep-going` as a pass.
- Fast pairs are laid early and stay. If the board is so dense that they wall in other pads, move parts, or route all again with `autoroute --negotiate --again` and check the pairs' limits afterwards.

The phases below say what happens inside, for boards described by a design module.

## Standard 4-Phase Workflow

### Phase 1: Placement (`fast_place.py` / scripted placement)
1. Reserve `0.65–1.00 mm` fanout halos around fine-pitch QFNs/connectors and locked high-speed prewires (`DSI`, `CSI`, `USB`, `SDMMC`).
2. Keep **all** parts out of split-plane isolation bands (`GAP_BAND`), anchor `AGND` parts inside the analog region, and place regulator/IC bypass capacitors within **`<= 3.5–4.0 mm` pad-edge-to-pad-edge** (`<= 2.0 mm` for switching converters).
3. Ensure edge-mounted side-entry connectors (`J_USB`, `J_HP`, `J_KEY`, `J_DBG`, `J_EXT`, `SW_*`) sit flush with the board wall and have their **mating mouth facing outward**.

### Phase 2: C-Accelerated Autorouting & Monotonic Optimization (`fast_route.py` + `_grid_astar.c`)
1. **Static Obstacle Map (`0.05 mm` grid, `F.Cu`/`B.Cu`/`In1.Cu`; `In2.Cu` solid `GND`/`AGND` plane — `0.0 mm` tracks)**:
   - Board/cutout margin `0.40 mm` tracks / `0.55 mm` vias; NPTH `d/2 + 0.32 + r`; SMD via-in-pad `WALL` `VIA_D/2 + 0.10`.
   - High-speed reference guard: `LAYER_KEEPOUTS` on `In1.Cu` + `REF_VIA = 0.85 mm` (`0.55 mm` antipad + `0.30 mm` `3h` margin) stamped with `GND`'s net ID on `stat_via` so `GND` stitching vias remain legal while foreign vias stay `>= 0.85 mm` away.
2. **Routing, Plane Taps & Two Strictly-Monotonic Cleanup Passes**:
   - Run QFN surface fanout + minimal fine-pitch connector plane pre-taps (`PRE_TAP_REFS`), then main A\* + mincut rip-up + Bully-Rip + 2-level straggler tree + Auto-Promote, followed by `route_plane_taps()` (`AGND` before `GND`, filtered by `plane_poly.buffer(-0.35)`).
   - **Pass 2a — `optimize_in1_layer()`**: lift signal traces off `In1.Cu` onto `F.Cu`/`B.Cu` under `step_penalty=20, via_penalty=120` (cuts `In1.Cu` usage from ~27% to `< 1–7%` with 0 regressions).
   - **Pass 2b — `optimize_detours()`** (`D.OPTIMIZE_DETOURS = True`): compare each net's `routed_mm + 2.5 * vias` against its octile MST lower bound and strictly re-route frozen detours without increasing `In1.Cu` usage.
   - **Bundles, `python -m pcb_fast_route.bundle`**: routes slow lines that go the same way side by side. Best once the supplies, fast lines and analog lines lie and before the board is full; on a full board it still helps, for some more vias. Read the output of `bundle groups` first and `--skip` what must stay alone (audio, feedback, switching nodes, supplies with signal-like names). Then refill the zones and repeat Phase 3.
   - **No design module, `python -m pcb_fast_route.autoroute board -o out`**: routes any placed `.kicad_pcb` or EasyEDA Pro board (`.epcb2`, `.eprj3`), keeping what is routed. Read its last lines: open nets and gaps that are too small are listed there, and the exit code is 1.
   - **EasyEDA Pro**: all checks and repairs take the `.epcb2` directly and write tracks and vias back into it. Run `python -m pcb_fast_route.easyeda info` first and read its `!` lines, which name what was not understood. Close the board in EasyEDA before writing; afterwards rebuild the pours and run EasyEDA's own DRC, which decides. Net classes are not read (use `--width`), blind vias are refused.

### Phase 3: Post-Route Engineering, SI & Track-Widening Gate (`pdn_check.py`, `eng_check.py`)
1. **Opportunistic DFM & Supply Track Widening (`apply_track_widening_to_pcb`)**:
   - Widen `0.100 mm` signal tracks up to `(0.127, 0.115, 0.105) mm` (eliminating JLCONE `< 0.105/0.13 mm` warnings) and supply branches (`VBAT`, `SYS`, `V5`, `V3V3`) up to `(0.30, 0.20, 0.15) mm` wherever foreign copper/pad/NPTH clearance permits; add `0.60–1.00 mm` trunks + dual vias on `>= 1 A` paths.
2. **Run `python -m pcb_fast_route.eng_check <board.kicad_pcb> --audit-routing`**:
   - **PDN DC resistance (`pdn_check`)**: 2D merged-copper Laplace solve `<= 40–60 mΩ` on primary supply ways, `0` unintended collinear overlaps.
   - **Decoupling & thermal vias**: every `U*` supply pin `<= 4.5 mm` from a ground cap; every exposed thermal pad has `>= 2–4` vias; `0` open vias in non-thermal SMD pads.
   - **Plane, skew, 3h & crosstalk**: `0.0 mm` tracks on `In2.Cu`; diff-pair intra-pair skew `<= 0.15–0.25 mm`; `0` foreign vias `< 0.85 mm` from HS traces; `0` foreign-track-touches-via (prevents silent `pcbnew.Save()` net-merge shorts!); analog/mic lines (`MIC*`, `AEC*`, `REF*`) keep parallel runs `< 0.45 mm` from `I2S`/`I2C` clocks below `6 mm`.
3. **Return paths, buses, repairs and droop (`si_pi.py`, `si_pi_fix.py`, `sim.py`)**, limits and reasons in `references/si-pi-rules.md`:
   - `si_pi init` writes a config; correct the net classes, fill in supplies with their amps and buses with their spread, then `si_pi check`. It finds gaps in the plane under fast lines, missing return vias, plane changes, bus spread, overloaded tracks and vias, far ground vias.
   - `si_pi_fix -o fixed.kicad_pcb` lays wide supply ways, length bumps, return, ground and thermal vias. Refill the zones, then repeat steps 2 to 4 on the new file. A capacitor too far away goes back to placement.
   - Simulate the supply with the largest load step (`sim.supply`, `sim.droop`, needs ngspice) and state the assumptions.
   - Go through the power-state table in section 3 of that file by hand: enable pins, straps, unpowered pins.
4. **Dual KiCad DRC (preserving `.kicad_pro` around any `pcbnew.Save()`)**:
   - Both saved-state and `--refill-zones --severity-all` KiCad DRC must report **`0` errors, `0` warnings (`0` `hole_to_hole`, `0` `via_dangling`, `0` `starved_thermal`), `0` unconnected, `0` schematic parity**.

### Phase 4: JLCPCB Manufacturing & Assembly Sign-Off (`cpl_check.py`)
1. **`verify_cpl_pins` & `verify_chip_orientations`**: compare every polarized component's CPL `(Mid X, Mid Y, Layer, Rotation)` against EasyEDA pad coordinates (catching 180° symmetric flips that JLCONE reports as `0 dangers`!).
2. **`verify_bom_cpl_parity`**: 1:1 SMT BOM ↔ SMT CPL designator parity; `0` leaked `DNP`, `TP_*`, or hand-solder items.
3. **`verify_edge_connectors_face_outward`**: confirm every edge port faces outward before ordering boards/enclosures.
4. **`verify_separate_drill_files` & `check_silkscreen_clear_of_holes`**: verify separate `*-PTH.drl` and `*-NPTH.drl` files (`0` co-located drills), ~78% windowed QFN EP solder paste, and `>= 0.18 mm` silkscreen-to-hole gap inside `Edge.Cuts`.

## References
- Stackup math, C kernel internals & router gotchas: `references/routing-playbook.md`
- SA placement cost model, QFN collars & sizing rules: `references/placement-guide.md`
- Signal, supply and circuit rules, repairs and simulation: `references/si-pi-rules.md`
- Post-route PDN/SI checks, track widening, KiCad pitfalls & JLCPCB CPL/DFM gates: `references/post-route-and-dfm-gates.md`
