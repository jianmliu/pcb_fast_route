# 4-Layer PCB Autorouting Playbook & Verified Gotchas

## 1. JLC04121H-3313 4-Layer Stackup & Design Rules
- **Layers**: `F.Cu` (L0), `In1.Cu` (L2, signal + solid GND reference under DSI/CSI/USB), `In2.Cu` (L3, solid split `GND` / `AGND` plane), `B.Cu` (L1).
- **Clearance (`CLR`)**: `0.10 mm` (JLC 4L standard: `0.09 mm`).
- **Signal width**: `0.10 mm` (`0.05 mm` grid = 2 cells).
- **Power widths**: `0.25 mm` as the first width for high-current buses, then measured with `si_pi.py` and widened where the drop is too high (`SYS`, `VBAT`, `VBUS`, `V5`, inductor switch nodes); `0.15 mm` for low-current logic/LDO rails (`V3V3`, `V2V8`, `V1V8`, `VSP`, `VSN`, `A3V3`, `CODEC_*`, `LED_*`); `0.10 mm` for `< 10 mA` analog filter branches (`A3V3_ADC`).
- **Vias**: **`0.50 mm` outer diameter / `0.30 mm` drill** (JLC no-fee `0.30 mm` drill class, saving ~\$38 over `0.20/0.25 mm` drills, with `0.10 mm` annular ring -> `0.60 - 0.15 - 0.25 = 0.20 mm` exact `hole_clearance`).
  - Avoid `0.45/0.30` and `0.30/0.15` when `min_hole_clearance = 0.20 mm` and `CLR = 0.10 mm`: both have `0.075 mm` annular rings (`0.075 + 0.10 = 0.175 < 0.20 mm`), producing 100+ `hole_clearance` DRC errors.
  - Avoid `0.40/0.20` unless dense BGA/QFN pitch forces it: `< 0.30 mm` drill adds ~\$38 at JLC (small-via fee + mandatory 4-wire Kelvin test + TG155).

## 2. C Kernel Architecture (`_grid_astar.c`)
- **0.05 mm native grid** with `uint16_t` static obstacle map (`stat`) and `int32_t` epoch-reset A* (`epoch` counter -> O(1) reset between searches).
- **Cauchy-Schwarz O(1) multi-net ref-counting**:
  - Maintains `dyn_cnt`, `dyn_sum`, `dyn_sq` per cell so `router_cell_conflict()` detects in O(1) whether ANY net other than `nval` occupies a cell, without storing per-cell net lists.
- **Entry-edge mincut rip cost**:
  - Charges `rip_cost` primarily when *entering* another net's obstacle halo rather than on every cell inside it, preventing A* from detouring wildly around wide buses while minimizing the distinct number of blocker nets crossed.
- **HV layer bias**:
  - Slight directional preference on `F.Cu` / `B.Cu` / `In1.Cu` reduces parallel-layer congestion without blocking short doglegs.

## 3. Verified Gotchas (Real Bugs Caught & Fixed)

| Symptom | Root Cause | Permanent Fix |
| --- | --- | --- |
| 130+ `hole_clearance` KiCad DRC errors | `0.45/0.30` or `0.30/0.15` via annular ring is `0.075 mm` (`< 0.10 mm`) | Use `0.50 / 0.30 mm` vias (`via_keep_mm = max(VIA_D/2 + CLR, VIA_DRILL/2 + 0.20) = 0.35 mm`). |
| 245 `via in SMD pad` in `output.py` | Step 6 SMD via keepout used `VIA_D/2 + 0.02` (`0.22 mm`), while `output.py` requires `>= 0.10 mm` ring-to-pad gap (`0.30 mm`) | Stamp `WALL` on `stat_via` over `pad_box + (VIA_D/2 + 0.10)` for all SMD pads (re-stamp `PREWIRE` `VIA_IN_PAD_OK` vias right after). |
| `0.0871 mm` diagonal clearance error on `0.15 mm` net | `0.15 mm` track stamped `rt = ceil(0.225 / 0.05) = 5` cells; 45° diagonal rounding drops to `0.0871 mm` | Add `+0.03 mm` safety margin to `rt` when `w > TRACK_W`. |
| `AGND` vias silently deleted by `output.py` | `drop_one_layer_vias()` only exempted `POUR_NET` (`GND`), deleting all single-layer `AGND` plane-tap vias | Exempt `POUR_NETS = {POUR_NET} | set(PLANES) | {pn for pn, _ in POUR_REGIONS}`. |
| Valid routed net (`VSN`) broken by `prune_stubs()` | `prune_stubs()` only checked endpoint-to-segment joins, not mid-segment same-net crossings | Add `seg.intersection(LineString(q))` to `on` in `prune_stubs()` so crossing tracks trim cleanly to the intersection vertex. |
| Ghost open on `V3V3` (router says 1 comp, KiCad says 2) | `_net_components()` used `buffer(0.02)` (`0.040 > 0.0353 mm` 45° near-miss) | Tighten `_net_components()` track buffer to `0.012 mm` (`0.024 < 0.0353 mm`) and snap T-junctions onto both `PREWIRE` and same-net dynamic tracks. |
| Out-of-plane `AGND`/`GND` pads connect to wrong via | `vias_now = pre_vias + self.routed_vias[nid]` included layer-change vias sitting *outside* the plane polygon | Filter `vias_now = [v for v in ... if plane_poly.contains(Point(v))]` with `plane_poly = Polygon(...).buffer(-0.35)`. |
| Pre-tapping all 195 `GND`/`AGND` pads slows routing 5x | Plane nets are unrippable (`PLANES`), so 195 pre-tapped vias become immovable obstacles across all 3 layers | Pre-tap ONLY tight fine-pitch connector rows (e.g. `J_Q5`'s 7 `GND` pins at `rad >= 0.85 mm`), and run `route_plane_taps()` after signal routing. |
| `route_net()` returns `True` when guard triggers | `while len(comps) > 1 and _guard < 120:` fell through to `return True` | Always return `len(comps) <= 1` and only clear `blocked_seeds` when `len(new_comps) < len(comps)`. |
| `edge` / `hole` violations in `output.py` | Router used `0.35 mm` edge and `0.25 mm` NPTH margins while `output.py` checks `0.30 mm` copper-to-edge/hole | Use `0.40 mm` board/cutout track margin and `d/2 + 0.32 + r` NPTH margin. |
| Rip-up tries web-routing 179 `GND` components (Issue #8) | `_find_blockers()` allowed pre-tapped `PLANES` stubs (`J_Q5` `GND`) into `blockers`, passing `GND` to `route_net()` | Filter `self.net_names[other_nid] in PLANES` out of `_find_blockers()`. |
| Foreign via punches through trace after rollback (Issue #9) | `_add_path()` appended immediate-via off-grid snap stubs (`[sp, p0]` / `[p1, ep]`) without calling `router_dyn_seg(+1)`, so `_stamp_net(-1)` underflowed overlapping ref-counts | Route all normal segments and endpoint snap stubs through `_record_track()` so `+1` and `-1` stamps are 100% symmetric. |
| 2x–10x frozen detours & mic-to-I2S crosstalk | Early rip-up laps detour around temporary congestion that later clears | Run `FastRouter.optimize_detours()` after `optimize_in1_layer()` and audit parallel Victim↔Aggressor runs with `eng_check.audit_detours_and_crosstalk()`. |
| KiCad DRC shows `0` shorts after scripted trace touches foreign via | `pcbnew.BOARD.Save()` silently merges a track's net into any touched via's net, and resets `.kicad_pro` rules | Run `eng_check.check_foreign_track_via_touches()` before saving, and backup/restore `.kicad_pro` bytes around `board.Save()`. |
