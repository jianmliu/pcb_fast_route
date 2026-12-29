# pcb-fast-route

C-accelerated **45-degree Grid A\* PCB autorouter**, **KRT-inspired Simulated Annealing placement optimizer**, **post-route 2D-Laplace PDN / SI / DFM engineering checker**, **JLCPCB SMT / CPL / drill verifier**, and **Agent Skill** for driving dense 4-layer KiCad PCBs (`JLC04161H-3313` / `JLC04121H-3313`, no-fee `0.50/0.30 mm` vias, zero SMD via-in-pad) to first-spin manufacturing readiness.

## Highlights

- **Native C 45° Grid A\* Kernel (`src/pcb_fast_route/_grid_astar.c`)**:
  - `0.05 mm` grid with O(1) epoch-reset A\* search and per-layer step/via penalties
  - **Cauchy-Schwarz O(1) multi-net ref-counting** (`dyn_cnt`, `dyn_sum`, `dyn_sq`) for exact dynamic copper conflict checks
  - Entry-edge mincut soft-cost rip-up probing (`strict=0`) + PathFinder congestion history + same-net/foreign via hole-to-hole guard
- **Multi-Stage Autorouter (`src/pcb_fast_route/fast_route.py`)**:
  - Auto-detected / configurable QFN & fine-pitch connector surface fanout pre-pass (`QFN_FANOUT_REFS`, `PRE_TAP_REFS`)
  - Exact `+1/-1` symmetric dynamic grid registration across all segments and immediate-via off-grid snap stubs (`_record_track`), plus `PLANES` protection during rip-up blocker probing
  - Segment-level rip-up (`_rip_intersecting`), Bully-Rip deadlock breaker, 2-level tree straggler recovery, and Auto-Promote pass
  - **Phase-2a `optimize_in1_layer()`**: strictly-monotonic outer-layer lift-out pass preserving unbroken `In1.Cu` ground reference
  - **Phase-2b `optimize_detours()`**: strictly-monotonic octile-MST detour & excess-via shortening pass
- **Simulated Annealing Placement Optimizer (`src/pcb_fast_route/fast_place.py`)**:
  - Minimizes MST wirelength, ratsnest crossings, fine-pitch IC fanout crowding, 2D congestion, and decoupling-cap distance while enforcing `PIN_TARGETS`, board-edge clearance, and `PREWIRE` clearances
- **Merged-2D-Copper Laplace PDN Solver (`src/pcb_fast_route/pdn_check.py`)**:
  - Unions all same-layer segments, pads, and vias via Shapely `unary_union` (immune to overlapping segment double-counting) and solves 2D sheet + Z-segmented physical via-barrel conductance ($G V = I$ at 60 °C copper) using SciPy or a built-in pure-NumPy Conjugate Gradient solver
- **Post-Route Engineering, SI & Track-Widening Gate (`src/pcb_fast_route/eng_check.py`)**:
  - Catches non-DRC electrical/SI defects on any `.kicad_pcb`: high-mΩ supply feeds, distant decoupling caps (`> 4.5 mm` edge-to-edge), missing thermal vias, `In2.Cu` solid-plane cuts, diff-pair intra-pair skew, `< 0.85 mm` 3h foreign vias near high-speed traces, open vias in non-thermal SMD pads, foreign-track-touches-via silent net-merge hazards, frozen detours, and analog/clock parallel crosstalk
  - Collision-free opportunistic post-route track widening (`plan_track_widening` / `apply_track_widening_to_pcb`: `0.100 -> 0.105/0.115/0.127 mm` for JLC DFM, `0.15/0.20/0.30 mm` for supplies)
- **JLCPCB SMT, CPL Polarity & Fab Archive Verifier (`src/pcb_fast_route/cpl_check.py`)**:
  - Verifies every pin of every polarized SMD part in CPL `(Mid X, Mid Y, Layer, Rotation)` against EasyEDA footprint pad coordinates (catching 180° symmetric flips that JLCONE reports as `0 dangers`), checks 2-pin `R_`/`C_` axis orientation, enforces 1:1 BOM↔CPL parity with zero DNP leak, checks outward-facing edge connectors, verifies separate `*-PTH.drl` / `*-NPTH.drl` Excellon drill files, and checks silkscreen-to-hole clearance
- **Reusable Agent Skill (`skills/pcb-autoroute/`)**:
  - Packaged as both a standalone `SKILL.md` (with `routing-playbook.md`, `placement-guide.md`, and `post-route-and-dfm-gates.md`) and an installable `plugin.json`

## Verified Benchmarks

| Board | Stackup / Vias | Router | Unrouted | KiCad DRC Errors | Unconnected | Runtime |
| --- | --- | --- | --- | --- | --- | --- |
| 302-part P4 Module (`80 × 144 mm`) | 4L `JLC04161H-3313`, `0.50/0.30 mm`, no via-in-pad | **`pcb-fast-route`** | **0 / 202** | **0** | **0** | ~3 min |
| 283-part Single-Sided Split / Handheld Family (`76–88 × 92 mm`) | 4L `JLC04161H-3313`, `0.50/0.30 mm`, `< 1–7%` `In1.Cu`, `0 mm` `In2.Cu` | **`pcb-fast-route` + post-gates** | **0** | **0** | **0** | ~2–4 min |
| 302-part P4 Bare-Chip (`80 × 144 mm`, 0.35 mm QFN) | 4L `JLC04121H-3313`, `0.40/0.20 mm`, no via-in-pad | **`pcb-fast-route`** | 23 | **0** | 60–66 | 5–8 min |
| 302-part P4 Bare-Chip (`80 × 144 mm`, 0.35 mm QFN) | 4L `JLC04121H-3313`, `0.40/0.20 mm`, no via-in-pad | KRT v0.24.18 (reference) | 47 | — | 81 | 45 min |

## Quick Start

### 1. Build & Run the Test Suite
```bash
make build
make test
```

Or install in editable mode:
```bash
pip install -e ".[dev]"
pytest -q
```

### 2. Autoroute a `PCB_DESIGN` Board Module
```bash
PCB_DESIGN=hardware.handheld.assistant_route \
  PYTHONPATH=.:src/pcb_fast_route \
  python src/pcb_fast_route/fast_route.py out/routed.pkl
```

### 3. Run Post-Route PDN & Engineering / SI / Crosstalk Gates on Any `.kicad_pcb`
```bash
# DC copper resistance between source and load (60 C copper, merged 2D polygons + Z-segmented vias)
PYTHONPATH=src python -m pcb_fast_route.pdn_check board.kicad_pcb --net VBAT --src J_BAT --dst U_CHG --max-mohm 50

# Full post-route engineering gate (decaps, thermal vias, In2 plane cuts, diff-pair skew, 3h HS guard, via-in-pad, crosstalk)
PYTHONPATH=src python -m pcb_fast_route.eng_check board.kicad_pcb --audit-routing
```

## Repository Layout
```
├── plugin.json                            # Agent plugin manifest (v0.2.0)
├── pyproject.toml                         # Python package configuration
├── Makefile                               # Build & test targets
├── src/pcb_fast_route/
│   ├── __init__.py                        # Kernel compiler/loader helpers
│   ├── _grid_astar.c                      # Native C 45-degree Grid A* engine
│   ├── fast_route.py                      # Multi-stage PCB autorouter + In1 lift-out + detour shortener
│   ├── fast_place.py                      # SA PCB placement optimizer
│   ├── sexpr.py                           # KiCad 8/9/10 S-expression parser
│   ├── pdn_check.py                       # Merged-2D-copper finite-difference DC PDN solver
│   ├── eng_check.py                       # Post-route engineering, SI, crosstalk & track-widening gate
│   └── cpl_check.py                       # JLCPCB CPL pin-1 polarity, BOM parity, connector & drill verifier
├── skills/pcb-autoroute/
│   ├── SKILL.md                           # Main 4-phase Agent Skill instructions
│   └── references/
│       ├── routing-playbook.md            # Stackup math, C kernel & verified router gotchas
│       ├── placement-guide.md             # SA cost model, collars & sizing rules
│       └── post-route-and-dfm-gates.md    # Beyond-DRC PDN/SI laws, KiCad pitfalls & JLCPCB SMT/DFM gates
└── tests/
    ├── test_grid_astar.py                 # Native C kernel unit tests
    ├── test_fast_route_fixes.py           # Rip-up symmetry, plane-blocker protection & detour shortening tests
    ├── test_pdn_and_eng_check.py          # 2D Laplace PDN, engineering/SI gates & track-widening tests
    └── test_cpl_and_fab_check.py          # JLCPCB CPL pin-1 flip, connector-mouth, separate-drill & silk tests
```

## License
MIT
