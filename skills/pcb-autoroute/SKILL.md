---
name: pcb-autoroute
description: End-to-end 4-layer PCB placement optimization, C-accelerated 45-degree Grid A* autorouting, and strict KiCad DRC convergence (0 errors, 0 unconnected, 0 SMD via-in-pad). Use when placing or autorouting dense 4-layer KiCad PCBs (e.g. JLC04121H-3313 stackup, split GND/AGND planes, locked MIPI/USB/SDMMC prewires, QFN/BGA fanouts) or diagnosing stubborn unrouted nets and KiCad DRC violations.
---

# PCB Placement & C-Accelerated Autorouting Skill

Drive dense 4-layer KiCad boards to **0 unrouted nets, 0 KiCad DRC errors, 0 unconnected items, and 0 SMD via-in-pad violations** without relaxing fab rules or resorting to paid via-in-pad.

## Core Principles

1. **Physics & Channel Conservation First**:
   - Before tuning router heuristics, check whether the package pitch + via geometry physically fits on 4 layers.
   - Example: a 104-pin `0.35 mm`-pitch QFN without via-in-pad hits a hard ~21–24 net channel-conservation floor on 4 layers (`JLC04121H-3313`, `0.40/0.20 mm` vias). A module/castellated or `>= 0.40 mm`-pitch layout has no such floor and reaches **0 / 0** cleanly once local corridors are opened.
2. **Use JLC No-Fee `0.50 / 0.30 mm` Vias on 4-Layer Boards**:
   - Any via drill `< 0.30 mm` (`0.25` / `0.20 mm`) triggers JLC's high-precision class (+\$38 on 5 pcs: small-via fee + mandatory 4-wire Kelvin test + TG155).
   - `0.45 / 0.30 mm` vias only have a `0.075 mm` annular ring -> triggers `hole_clearance` violations (`0.075 + 0.10 = 0.175 < 0.20 mm`).
   - **`0.50 / 0.30 mm`** vias stay in JLC's no-fee `0.30 mm` drill class AND have a `0.10 mm` annular ring (`0.60 - 0.15 - 0.25 = 0.20 mm` exact `hole_clearance`) -> **0 `hole_clearance` errors** under strict JLC 4-layer rules.
3. **Zero SMD Via-in-Pad (`m = VIA_D / 2 + 0.10`)**:
   - Keep routed via centers at least `VIA_D / 2 + 0.10 mm` (`0.30 mm` for `0.40 mm` vias) from every SMD pad edge (re-stamping only explicit `VIA_IN_PAD_OK` thermal/exposed-pad prewire vias).
   - Give passives `>= 0.45 mm` courtyard margin in placement so a `0.40 mm` via + `0.10 mm` clearance on both sides (`0.60 mm` total) can legally drop between adjacent passives.
4. **Never Seal Corridors with Keepouts**:
   - Check that antenna keepouts (`ANT`), flex slots, and split-plane isolation bands (`GAP_BAND`) do not overlap or pinch below `3–4 mm`.
   - Keep **all** auto-placed parts (including `AUDIO_PARTS`) out of `GAP_BAND` so pads never land on top of a 3-layer keepout wall.
   - Anchor `AGND_PARTS` inside `AUDIO_REGION` during placement so they never drift 30+ mm into digital ground.

## Standard Workflow

### Phase 1: Placement (`fast_place.py` / scripted placement)
1. Reserve fanout collars around fine-pitch QFNs (`0.65–0.85 mm`) and locked high-speed prewire corridors (`DSI`, `CSI`, `USB`, `SDMMC`).
2. Reserve `GAP_BAND` on the placement occupancy grid so no part pad sits on the isolation slot.
3. Use `>= 0.45 mm` courtyard spacing between passives for legal `0.40 mm` via landing pockets.
4. If optimizing an existing placement, run `fast_place.py` (SA optimizer minimizing MST wirelength + ratsnest crossings + QFN front-fanout halo + 2D congestion + decap distance, with hard `PIN_TARGETS` and `0.30 mm` board-edge pad clearance).
5. Verify pre-route KiCad DRC reports **0 violations** before routing.

### Phase 2: C-Accelerated Autorouting (`fast_route.py` + `_grid_astar.c`)
1. **Static Obstacle Map (`0.05 mm` grid, 3 signal layers `F.Cu`, `B.Cu`, `In1.Cu`; `In2.Cu` solid `GND`/`AGND` plane)**:
   - Board outline & cutout clearance: `0.40 mm` tracks, `0.55 mm` vias.
   - NPTH hole clearance: `d / 2 + 0.32 + copper_radius`.
   - SMD via-in-pad keepout: `VIA_D / 2 + 0.10` (`WALL` on `stat_via`).
   - **High-speed reference-plane protection (`In1.Cu` GND under `F.Cu` diff pairs & SDMMC)**: reserve `LAYER_KEEPOUTS` on `In1.Cu` for **all** high-speed corridors (`DSI`, `CSI`, `USB` including `U_ESD -> J_USB` tail, and `SDMMC`), and enforce `VIA_KEEPOUTS` / `REF_VIA = 0.85 mm` (`0.55 mm` antipad + `0.30 mm` `3h` margin) on `stat_via` (stamped with `GND`'s net ID so `GND` stitching vias are still allowed with zero antipad while all foreign vias stay `>= 0.85 mm` away).
2. **Pre-Passes**:
   - Deterministic QFN & fine-pitch connector (`J_Q5`) surface fanout on `B.Cu` (no vias).
   - Minimal targeted plane pre-taps ONLY for ultra-tight connector rows (e.g. `J_Q5` `GND`, `rad >= 0.85 mm`) — never pre-tap all 200 plane pads before signal routing (creates immovable obstacles).
3. **Main Routing & Rip-Up**:
   - Order: short local signals -> power buses -> long signals.
   - Segment-level rip-up (`_rip_intersecting`) with entry-edge mincut probe (`strict=0`) + PathFinder history congestion + Bully-Rip deadlock breaker + 2-level tree straggler recovery + Auto-Promote pass (promotes final `<= 6` stragglers to front of `order` with global monotonic gate).
   - Use `0.012 mm` centerline buffer in `_net_components()` (tighter than 45-degree near-misses at `0.0353 mm`, compatible with `0.01 mm` stub pruning) and snap T-junctions onto both `PREWIRE` and same-net dynamic tracks.
4. **Plane Pad Taps (`route_plane_taps()`)**:
   - Tap split planes (`AGND`) **before** full-board `GND` (`sorted(PLANES, key=lambda k: plane_polys[k].area)`) so `GND` stitching vias never wall off split-plane exit corridors.
   - Filter valid plane-via targets strictly by `plane_poly.buffer(-0.35).contains(Point(vx, vy))` so out-of-plane layer-change vias are never mistaken for `In2.Cu` plane taps.
   - For any remaining deferred pads (especially split-plane edge pads like `R_AGND` or remote `AGND` mics), try fresh-via drop inside `poly.buffer(-0.35)` + 2-level blocker recovery.
5. **Outer-Layer-First `In1.Cu` Lift-Out Pass (`optimize_in1_layer()`)**:
   - On 4-layer Sig/GND/GND/Sig boards (Tanmatsu style), do **not** apply heavy `In1.Cu` penalties during Phase 1 (which can wall off `B.Cu` plane pads or stall convergence).
   - Instead, converge Phase 1 + `route_plane_taps()` to 0 open nets first, then set `IN1_OPTIMIZE_STEP_PENALTY = 20` and `IN1_OPTIMIZE_VIA_PENALTY = 120` in the design module to run `optimize_in1_layer()` via `router_set_layer_cost()`: 5 strictly-monotonic rounds lift routed signal nets off `In1.Cu` onto `F.Cu`/`B.Cu` (keeping a re-route only if it succeeds strictly and reduces `In1.Cu` length by `> 0.2 mm` without excessive detour — 0 regressions guaranteed, cutting `In1.Cu` routing from ~27% down to ~6–7% and keeping the `In1.Cu` `GND` reference plane ~76% unbroken).

### Phase 3: Export & Strict Verification
1. Post-process via `output.py`:
   - `drop_one_layer_vias()` must exempt **all** `PLANES` and `POUR_REGIONS` nets (including `AGND`, not just `GND`).
   - `prune_stubs()` must check mid-segment same-net crossings (`seg.intersection(LineString(q))`) so T-joined tracks are trimmed to the exact crossing point instead of deleted.
2. Export KiCad PCB (`kicad_export.py`) and Gerbers (`gerber.zip`).
3. Run **both** `kicad-cli pcb drc --format json --severity-all` and **`kicad-cli pcb drc --refill-zones --format json --severity-all`** (treating `hole_to_hole`, `holes_co_located`, `via_dangling`, and `starved_thermal` as hard failures!) and verify:
   - **`0` error violations**
   - **`0` warnings (0 drill collisions, 0 dangling vias)**
   - **`0` unconnected items**
   - **`0` `output.py` DRC errors**

## References
- Detailed algorithm notes, stackup math, and verified gotchas: `references/routing-playbook.md`
- Placement cost model, QFN collars, and board sizing trade-offs: `references/placement-guide.md`
