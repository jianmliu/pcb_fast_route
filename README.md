# pcb-fast-route

C-accelerated **45-degree Grid A\* PCB autorouter**, **KRT-inspired Simulated Annealing placement optimizer**, and **Agent Skill** for driving dense 4-layer KiCad PCBs (`JLC04121H-3313`, `0.40/0.20 mm` vias, zero SMD via-in-pad) to **0 unrouted nets / 0 KiCad DRC errors / 0 unconnected items**.

## Highlights

- **Native C 45° Grid A\* Kernel (`src/pcb_fast_route/_grid_astar.c`)**:
  - `0.05 mm` grid with O(1) epoch-reset A\* search
  - **Cauchy-Schwarz O(1) multi-net ref-counting** (`dyn_cnt`, `dyn_sum`, `dyn_sq`) for exact dynamic copper conflict checks
  - Entry-edge mincut soft-cost rip-up probing (`strict=0`) + PathFinder congestion history + HV layer bias
- **Multi-Stage Autorouter (`src/pcb_fast_route/fast_route.py`)**:
  - Deterministic QFN & fine-pitch connector surface fanout pre-pass
  - Segment-level rip-up (`_rip_intersecting`), Bully-Rip deadlock breaker, 2-level tree straggler recovery, and Auto-Promote pass with global monotonic gate
  - Strict `0.30 mm` SMD via-in-pad clearance (`VIA_D/2 + 0.10 mm`), `0.40 mm` board/cutout margin, `0.32 mm` NPTH clearance
  - In-plane filtered `GND` / `AGND` split-plane pad tapping
- **Simulated Annealing Placement Optimizer (`src/pcb_fast_route/fast_place.py`)**:
  - Minimizes MST wirelength, ratsnest crossings, fine-pitch IC fanout crowding, 2D congestion, and decoupling-cap distance while enforcing `PIN_TARGETS`, board-edge clearance, and `PREWIRE` clearances
- **Reusable Agent Skill (`skills/pcb-autoroute/`)**:
  - Packaged as both a standalone `SKILL.md` (with detailed routing playbook & placement guide) and an installable `plugin.json`

## Verified Benchmarks

| Board | Stackup / Vias | Router | Unrouted | KiCad DRC Errors | Unconnected | Runtime |
| --- | --- | --- | --- | --- | --- | --- |
| 302-part P4 Module (`80 × 144 mm`) | 4L `JLC04121H-3313`, `0.40/0.20 mm`, no via-in-pad | **`pcb-fast-route`** | **0 / 202** | **0** | **0** | ~3 min |
| 302-part P4 Bare-Chip (`80 × 144 mm`, 0.35 mm QFN) | 4L `JLC04121H-3313`, `0.40/0.20 mm`, no via-in-pad | **`pcb-fast-route`** | 23 | **0** | 60–66 | 5–8 min |
| 302-part P4 Bare-Chip (`80 × 144 mm`, 0.35 mm QFN) | 4L `JLC04121H-3313`, `0.40/0.20 mm`, no via-in-pad | KRT v0.24.18 (reference) | 47 | — | 81 | 45 min |

## Quick Start

### 1. Build & Test the C Kernel
```bash
make build
make test
```

Or install in editable mode:
```bash
pip install -e ".[dev]"
pytest -q
```

### 2. Run on a `PCB_DESIGN` Board Module
```bash
PCB_DESIGN=hardware.handheld.assistant_route \
  PYTHONPATH=.:src/pcb_fast_route \
  python src/pcb_fast_route/fast_route.py out/routed.pkl
```

### 3. Use as an Agent Skill / Plugin
- Point your coding agent (Antigravity, Claude Code, Codex, Cursor) to `skills/pcb-autoroute/SKILL.md`, or install this repository as a plugin via `plugin.json`.

## Repository Layout
```
├── plugin.json                            # Agent plugin manifest
├── pyproject.toml                         # Python package configuration
├── Makefile                               # Build & test targets
├── src/pcb_fast_route/
│   ├── __init__.py                        # Kernel compiler/loader helpers
│   ├── _grid_astar.c                      # Native C 45-degree Grid A* engine
│   ├── fast_route.py                      # Full multi-stage PCB autorouter
│   └── fast_place.py                      # SA PCB placement optimizer
├── skills/pcb-autoroute/
│   ├── SKILL.md                           # Main Agent Skill instructions
│   └── references/
│       ├── routing-playbook.md            # Stackup math, algorithms & verified gotchas
│       └── placement-guide.md             # SA cost model, collars & sizing rules
└── tests/
    └── test_grid_astar.py                 # Self-contained C kernel unit tests
```

## License
MIT
