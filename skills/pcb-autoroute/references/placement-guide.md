# PCB Placement & Board Sizing Guide

## 1. Channel Conservation: Bare-Chip vs. Module on 4 Layers
- **Bare-chip 104-pin `0.35 mm`-pitch QFN (`U_P4`)** on 4 layers (`80 × 144 mm`, no via-in-pad):
  - Even with KRT-inspired SA placement (`fast_place.py`) and C-accelerated routing (`fast_route.py`), 4 layers hit a physical escape floor of **~21–24 unrouted nets / 60–66 unconnected items** (vs. KRT v0.24.18's 47 open nets / 81 unconnected in 45 min).
  - Breaking that floor on bare-chip requires either **6 layers** or **via-in-pad (POFV)**.
- **Module-based 4-layer board (`80 × 144 mm`, `JLC04121H-3313`, `0.40/0.20 mm` vias, no via-in-pad)**:
  - No `0.35 mm` QFN bottleneck; enlarging from `76 × 136 mm` to `80 × 144 mm` opens an `8.0 mm` corridor below `ANT_KEEPOUT` and gives every passive `>= 0.45 mm` courtyard spacing.
  - Converges to **0 unrouted nets / 0 KiCad DRC errors / 0 unconnected items / 0 SMD via-in-pad** in ~2–3 minutes.

## 2. KRT-Inspired SA Placement Cost Model (`fast_place.py`)
`fast_place.py` optimizes passive & non-anchor IC positions using Simulated Annealing over:
1. **MST Wirelength** (minimum spanning tree per net, weighted by net criticality).
2. **Ratsnest Crossings** (exact segment-intersection count between net MST edges).
3. **Fine-Pitch IC Fanout Halo** (penalizes crowding within `0.65–0.85 mm` of QFN edges).
4. **2D Congestion Grid** (tracks routed-corridor density across `2 mm` tiles).
5. **Decoupling Cap Proximity** (`PIN_TARGETS` hard distance limits for bypass caps to IC power pins).
6. **Hard Constraints**: `0.30 mm` board-edge pad clearance, zero courtyard overlaps, `GAP_BAND` exclusion, and `PREWIRE` clearance repair.

## 3. Placement Rules for Zero-DRC 4-Layer Routing
- **QFN Fanout Collars**: Reserve `0.65–0.85 mm` around fine-pitch QFNs (`U_ADC`, `U_DAC`, `U_CHG`, `U_KBD`, `U_GAUGE`) so B.Cu surface fanout can escape cleanly before dropping vias.
- **Passive Courtyard Margin**: Use `margin >= 0.45 mm` so adjacent SMD pads have `>= 0.60 mm` gap — the minimum for a `0.40 mm` via + `0.10 mm` clearance on both sides; a `0.50 mm` via needs `0.70 mm`.
- **Capacitors First**: Place each bypass capacitor within `4 mm` of its supply pin, on the same ground as the chip.
- **Say which chip each capacitor belongs to.** On a rail like 3V3 the netlist does not say it, and going by the nearest chip only confirms a wrong place. `cap_owner.py` goes by what you state, then by the name (`C_PA_10U` belongs to `U_PA`), then by the only chip on the net; the rest it lists as unknown. State those: `CAP_OWNERS = {'C12': 'U3.7', 'C13': None}` in the placement module, `"cap_owners"` in the `si_pi` config, or the footprint field `Owner` in KiCad. `si_pi`'s `cap_owner` check reports a capacitor over 5 mm from its chip. (`Check.pin_targets` is only the nearest capacitor of each pin on the finished board, not who owns it.)
- **Split-Plane Discipline (`AGND` / `GND`)**:
  - Mark `GAP_BAND` (minus `AGND_WINDOW`) as blocked for **all** parts, including `AUDIO_PARTS`.
  - Weight `AGND_PARTS` targets 10x toward placed `AUDIO_PARTS` so caps like `C_SDA` stay inside `AUDIO_REGION` instead of drifting 30+ mm to digital ICs.
- **Rigid Prewire Translation**: When enlarging a board, shift the entire locked high-speed block (`MODULE`, `J_Q5`, `J_CAM`, `U_ESD`, `SD`) by a single rigid `(DX, DY)` in PCB frame so MIPI DSI, MIPI CSI, USB 2.0, and SDMMC meanders keep **0.000 mm** length-matching drift.
