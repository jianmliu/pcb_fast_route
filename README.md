# pcb-fast-route

C-accelerated **45-degree Grid A\* PCB autorouter**, **KRT-inspired Simulated Annealing placement optimizer**, **post-route 2D-Laplace PDN / SI / DFM engineering checker**, **JLCPCB SMT / CPL / drill verifier**, and **Agent Skill** for driving dense 4-layer KiCad PCBs (`JLC04161H-3313` / `JLC04121H-3313`, no-fee `0.50/0.30 mm` vias, zero SMD via-in-pad) to first-spin manufacturing readiness.

## Start Here: One Command, in This Order

```bash
PYTHONPATH=src python -m pcb_fast_route.flow init  board > rules.json         # its guesses: correct them, fill in every "?"
PYTHONPATH=src python -m pcb_fast_route.flow run   board rules.json -o out    # .kicad_pcb or EasyEDA Pro .epcb2
PYTHONPATH=src python -m pcb_fast_route.flow check board rules.json           # the same checks on a board that is routed already
```

| Step | What is done | What must hold before the next one |
| --- | --- | --- |
| 0 `core` | Only for a board made from an older one: the proven parts and the copper between them come over as one block, locked ([below](#a-board-made-from-a-proven-one)) | Same places, same nets, all of its copper, nothing new too close to it |
| 1 `owner` | Nothing is routed. Each small part is matched to the part it belongs to, by statement, circuit role and name, never by where it stands | It stands there. Parts that it cannot tell are listed, not guessed |
| 2 `supply` | Feedback lines of the converters, then supplies as wide as their current needs, converter switch nodes, ground vias | Loss from source to load within its limit, capacitors near, no overloaded track or via |
| 3 `fast` | Pairs side by side on the outer layers, then single fast lines | Length, skew and ground below within their limits |
| 4 `quiet` | Audio and other sensitive lines one by one (more of them in `"sensitive"`), then clocks | They do not run beside fast lines |
| 5 `slow` | All others at once by negotiation; those that go the same way run in bundles and turn together. If room runs out, the quiet lines may move too | Every net is whole, no short, no long detour |
| 6 `final` | | Every check once more: a later step may have spoilt an earlier one |

It stops at the first step that does not pass, with exit code 1. **"Everything is connected" is not a pass**: a line can be joined and twice as long as it should be.

- **Placement decides.** If a step does not pass, look at the owners and the placement first, before a bigger board or another run of the router.
- State in `rules.json`: `supplies` (from, to, amps: without them step 2 does not pass), `owners` for every `"?"`, `switches` for a multiplexer's ends, `pair_max_mm` where an interface has its own limit (`{"USB_DP": 50}`), `route.widths`.
- A finding that is meant to be so: `"accept": {"owner R12": "the reason"}`.
- The single tools below (`owner`, `autoroute`, `bundle`, `si_pi`, `si_pi_fix`) are what it calls. Use them for one job on a board; use `flow` for a new one.
- With `kicad-cli` installed the pours are rebuilt after each step. Without it, and in EasyEDA Pro, rebuild them in the program and run `flow check` again.

### A Board Made from a Proven One

Keep what works, route only what is new. Give the older board and the parts or nets to keep in `rules.json`:

```json
"core": {"board": "older.kicad_pcb", "parts": ["U1", "C1*", "J2"], "nets": ["CSI_*"], "at": [12.0, 0, 90]}
```

- `parts` stand as they did, and the copper between them comes along; `nets` come whole, with the parts on them. Copper that led to other parts is cut back to the last joint.
- `at` is how far the block moves (x, y in mm, turn in degrees). Left out, it is read from where most of these parts stand now. `refs` (`{"U1": "U7"}`) is for parts with a new name; new net names are read from the pads.
- The block is not routed again, not lengthened and not ripped up. At the end every fast pair and line is compared with the older board: **longer by more than 10 % and 2 mm, or one more via, is not a pass** (`limits`: `core_longer`, `core_longer_mm`). A line that leads to another part now is listed, not judged.
- A finding that the older board has too, no worse, at the kept part, is printed as accepted.
- The new board's netlist and footprints must be there already. On EasyEDA Pro boards parts cannot be moved from here: place the block first; its tracks are brought over, but not locked in the editor.
- Another dielectric below the outer layers is a finding, if both files state their stackup: the impedances would not be the proven ones.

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
- **Signal & Supply Repairs (`src/pcb_fast_route/si_pi.py`, `si_pi_fix.py`)**, for what `eng_check` finds or does not look at:
  - Finds gaps in the plane under fast lines (from the filled copper), missing return vias, plane changes, bus spread, track and via current (IPC-2221), capacitor and ESD ground vias
  - Finds nets in several pieces, copper of two nets that touches (a program that saves the board may then rename one, and no rule check sees it), pads whose net is not the intended one, and lines sent round the board
  - Repairs into a new board file: wide supply ways, length bumps, return vias, ground vias, thermal vias
  - `gate()` stops an export script while findings are left; exceptions need a written reason
- **Owners (`src/pcb_fast_route/owner.py`, `cap_owner.py`)**: which part each small part belongs to, and whether it stands there
  - Series resistors (the driving end, from the schematic's pin types), feedback dividers, inductors, crystals, ESD parts, diodes, capacitors; light and key drivers (beside what they drive); switches between two hosts and a connector (on the way)
  - `python -m pcb_fast_route.owner board` prints the table and what it could not tell
- **Negotiated routing (`src/pcb_fast_route/negotiate.py`, `autoroute --negotiate`)**: for dense boards. All nets at once, overlaps allowed at first and dearer each lap; lines of a group run and turn together from the first lap
- **Bundles (`src/pcb_fast_route/bundle.py`)**: routes slow lines that go the same way side by side, as a person does
  - Groups lines by where both ends lie; clocks, fast pairs, quiet analog lines and supplies are left out
  - Takes them off a finished board together and routes them again: a lane beside a mate is cheaper than any other, crossings get dearer each lap
  - Writes the result only if every line is whole and the score (length, vias, length run alone) is better
- **EasyEDA Pro boards (`src/pcb_fast_route/easyeda.py`)**: every checker, repair and router here also takes an `.epcb2`, or the `.eprj3` of a project with one board, and writes tracks and vias back into it
- **Whole boards without a design module (`src/pcb_fast_route/autoroute.py`)**: routes a placed `.kicad_pcb` or EasyEDA Pro board in one command, then checks clearances, holes and that every net is whole
- **Simulation (`src/pcb_fast_route/sim.py`)**: line impedance and crosstalk from a 2D field solution, supply droop with ngspice
- **JLCPCB SMT, CPL Polarity & Fab Archive Verifier (`src/pcb_fast_route/cpl_check.py`)**:
  - Verifies every pin of every polarized SMD part in CPL `(Mid X, Mid Y, Layer, Rotation)` against EasyEDA footprint pad coordinates (catching 180° symmetric flips that JLCONE reports as `0 dangers`), checks 2-pin `R_`/`C_` axis orientation, enforces 1:1 BOM↔CPL parity with zero DNP leak, checks outward-facing edge connectors, verifies separate `*-PTH.drl` / `*-NPTH.drl` Excellon drill files, and checks silkscreen-to-hole clearance
- **Reusable Agent Skill (`skills/pcb-autoroute/`)**:
  - Packaged as both a standalone `SKILL.md` (with `routing-playbook.md`, `placement-guide.md`, `post-route-and-dfm-gates.md`, and `si-pi-rules.md`) and an installable `plugin.json`

## Verified Benchmarks

| Board | Stackup / Vias | Router | Unrouted | KiCad DRC Errors | Unconnected | Runtime |
| --- | --- | --- | --- | --- | --- | --- |
| 302-part P4 Module (`80 × 144 mm`) | 4L `JLC04161H-3313`, `0.50/0.30 mm`, no via-in-pad | **`pcb-fast-route`** | **0 / 202** | **0** | **0** | ~3 min |
| 283-part Single-Sided Split / Handheld Family (`76–88 × 92 mm`) | 4L `JLC04161H-3313`, `0.50/0.30 mm`, `< 1–7%` `In1.Cu`, `0 mm` `In2.Cu` | **`pcb-fast-route` + post-gates** | **0** | **0** | **0** | ~2–4 min |
| 302-part P4 Bare-Chip (`80 × 144 mm`, 0.35 mm QFN) | 4L `JLC04121H-3313`, `0.40/0.20 mm`, no via-in-pad | **`pcb-fast-route`** | 23 | **0** | 60–66 | 5–8 min |
| 302-part P4 Bare-Chip (`80 × 144 mm`, 0.35 mm QFN) | 4L `JLC04121H-3313`, `0.40/0.20 mm`, no via-in-pad | KRT v0.24.18 (reference) | 47 | — | 81 | 45 min |

Signal and supply checks against [DeepPCB](https://github.com/arx-lab/deeppcb), whose AI-made layouts mostly pass DRC and mostly fail engineering gates (`benchmarks/`, needs a clone of DeepPCB):

| | Result |
| --- | --- |
| Agreement of `si_pi` with the published verdicts, six gates, 48 layouts each | 288 / 288 |
| Exposed pads without thermal vias, repaired | 30 / 30 |
| ESD parts without a near ground via, repaired | 22 / 30 (no room at the others) |
| DDR lanes out of length, repaired | 7 / 31 (no room between the lines at the others) |
| New KiCad rule errors from the repairs | 0 |

These are calculations on board files, not measurements on hardware.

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

### 4. Check Return Paths and Buses, Repair, Simulate
```bash
PYTHONPATH=src python -m pcb_fast_route.si_pi init  board.kicad_pcb > si_pi.json     # guesses net classes; correct them, add supplies and buses
PYTHONPATH=src python -m pcb_fast_route.si_pi check board.kicad_pcb si_pi.json       # exit code 1 while findings are left
PYTHONPATH=src python -m pcb_fast_route.si_pi_fix   board.kicad_pcb si_pi.json -o fixed.kicad_pcb
kicad-cli pcb drc --refill-zones --save-board --severity-all fixed.kicad_pcb
```
Rules, limits and their reasons: `skills/pcb-autoroute/references/si-pi-rules.md`. ngspice is needed only for the droop simulation.

### 5. Route Lines Side by Side
```bash
PYTHONPATH=src python -m pcb_fast_route.bundle groups board.kicad_pcb                      # which lines go the same way
PYTHONPATH=src python -m pcb_fast_route.bundle route  board.kicad_pcb -o new.kicad_pcb --skip 'AUDIO_*,LED_A'
kicad-cli pcb drc --refill-zones --save-board --severity-all new.kicad_pcb
```
On two dense 4-layer boards of about 85 mm that were already routed, the length that grouped lines run alone fell by about 30 to 40 %, for 1 to 4 % more track and up to one via in five more (a higher `--via-mm` trades one for the other). On a new board, use it once the supplies and fast lines lie, while there is room. It uses the two outer layers only.

### 6. Route a Placed Board, KiCad or EasyEDA Pro
```bash
PYTHONPATH=src python -m pcb_fast_route.autoroute board.kicad_pcb -o routed.kicad_pcb --track 0.2 --neck 0.15 --width 'VBUS=0.5'
PYTHONPATH=src python -m pcb_fast_route.autoroute project/pcb/PCB1.epcb2 -o project/pcb/PCB1.epcb2      # keeps PCB1.epcb2.bak
```
What is already routed stays; `--again NET,...` takes nets away first, `--skip NET,...` leaves them to a pour. Exit code 1 while a net is open or a gap is too small.

**EasyEDA Pro** (4.x project folders, `.eprj3` with `pcb/*.epcb2`):
```bash
PYTHONPATH=src python -m pcb_fast_route.easyeda info  PCB1.epcb2                        # what was read, and what was not understood
PYTHONPATH=src python -m pcb_fast_route.si_pi check   PCB1.epcb2 si_pi.json              # likewise eng_check, pdn_check, si_pi_fix, bundle
PYTHONPATH=src python -m pcb_fast_route.easyeda kicad PCB1.epcb2 -o board.kicad_pcb      # to work on it as a KiCad board
PYTHONPATH=src python -m pcb_fast_route.easyeda back  PCB1.epcb2 board.kicad_pcb -o PCB1.epcb2
```
- Close the board in EasyEDA before writing to its file. Afterwards open it, rebuild the pours and run the DRC there: touched pours are marked as not filled.
- Only tracks and vias go back, added at the end of the file as EasyEDA does itself. Parts, nets, rules and outline stay as they are; a KiCad copy with moved parts is refused.
- Rules are the board's default ones. Net classes and rules for single nets are not read: give wide nets with `--width`.
- EasyEDA's DRC (seen in 4.1.148) does not report vias inside a region that forbids vias. The router here keeps them out.
- Tried on a 13-part, 4-layer test board with parts on both sides, turned parts, slots, keep-outs and an inner plane: 62 pads read within 0.1 mil of what EasyEDA itself says, and after routing, write-back and a pour rebuild EasyEDA Pro 4.1.148 reports 0 DRC messages and no open net (31 open before).
- Not supported: blind and buried vias, more than three routed layers (both outer ones and one inner), text and pictures on copper (reported by `info`), the old `.epro` and `.json` formats.

## Repository Layout
```
├── plugin.json                            # Agent plugin manifest (v0.6.0)
├── pyproject.toml                         # Python package configuration
├── Makefile                               # Build & test targets
├── src/pcb_fast_route/
│   ├── __init__.py                        # Kernel compiler/loader helpers
│   ├── _grid_astar.c                      # Native C 45-degree Grid A* engine
│   ├── flow.py                            # START HERE: the whole order in one command, checked after every step
│   ├── core.py                            # Parts and copper kept from an older board
│   ├── owner.py                           # Which part each small part belongs to
│   ├── cap_owner.py                       # The same for capacitors
│   ├── negotiate.py                       # Dense boards: all nets at once, in bundles
│   ├── fast_route.py                      # Multi-stage PCB autorouter + In1 lift-out + detour shortener
│   ├── fast_place.py                      # SA PCB placement optimizer
│   ├── sexpr.py                           # KiCad 8/9/10 S-expression parser
│   ├── pdn_check.py                       # Merged-2D-copper finite-difference DC PDN solver
│   ├── eng_check.py                       # Post-route engineering, SI, crosstalk & track-widening gate
│   ├── kicad_board.py                     # .kicad_pcb reader and writer with filled zones, routed lengths
│   ├── pdn.py                             # Supply copper with zones: resistance, current per track and via
│   ├── si_pi.py                           # Return paths, buses, current, grounds; gate for order files
│   ├── si_pi_fix.py                       # Repairs for the findings
│   ├── bundle.py                          # Lines that go the same way, routed side by side
│   ├── easyeda.py                         # EasyEDA Pro .epcb2 reader, KiCad converter, write-back of tracks and vias
│   ├── autoroute.py                       # Routes a placed KiCad or EasyEDA Pro board without a design module
│   ├── sim.py                             # Line impedance, crosstalk, supply droop
│   └── cpl_check.py                       # JLCPCB CPL pin-1 polarity, BOM parity, connector & drill verifier
├── benchmarks/                            # Comparison with DeepPCB (needs a clone)
├── skills/pcb-autoroute/
│   ├── SKILL.md                           # Main 4-phase Agent Skill instructions
│   └── references/
│       ├── routing-playbook.md            # Stackup math, C kernel & verified router gotchas
│       ├── placement-guide.md             # SA cost model, collars & sizing rules
│       ├── si-pi-rules.md                 # Signal, supply and circuit rules, repairs, simulation
│       └── post-route-and-dfm-gates.md    # Beyond-DRC PDN/SI laws, KiCad pitfalls & JLCPCB SMT/DFM gates
└── tests/
    ├── test_grid_astar.py                 # Native C kernel unit tests
    ├── test_fast_route_fixes.py           # Rip-up symmetry, plane-blocker protection & detour shortening tests
    ├── test_pdn_and_eng_check.py          # 2D Laplace PDN, engineering/SI gates & track-widening tests
    ├── test_flow.py                       # The whole order, and the limits that stop it
    ├── test_core.py                       # A block kept from an older board
    ├── test_owner.py                      # Owners by role, open nets, shorts
    ├── test_cap_owner.py                  # Owners of capacitors
    ├── test_negotiate.py                  # Negotiated routing
    ├── test_bundle.py                     # Grouping, side-by-side routing and clean-up of old copper
    ├── test_easyeda.py                    # EasyEDA Pro boards: read, routed, written back
    ├── test_si_pi.py                      # Checks, repairs and simulations on small drawn boards
    └── test_cpl_and_fab_check.py          # JLCPCB CPL pin-1 flip, connector-mouth, separate-drill & silk tests
```

## License
MIT
