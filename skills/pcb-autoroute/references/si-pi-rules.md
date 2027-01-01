# Signal, supply and circuit rules that DRC does not check

A board can pass DRC and still be wrong. In the DeepPCB benchmark ([arXiv 2612.22897](https://arxiv.org/abs/2612.22897)), 97 % of 672 AI-made layouts pass DRC and 31 % pass every engineering gate. The rules below come from the revisions of several dense 4-layer boards. They go with `post-route-and-dfm-gates.md` (`eng_check.py`, `cpl_check.py`): `eng_check` needs no config and also covers vias in pads and tracks touching foreign vias, `si_pi` needs a config and covers return paths, buses, current and repairs. Where both measure the same thing (supply resistance, pair skew, capacitor distance), the resistance agreed within 3 % on three boards. `si_pi.py` measures most of the rules below; the rest are marked **by hand**.

Limits are defaults in `si_pi.LIMITS`. Those marked *own* are working values without a standard behind them: change them per board under `limits`.

## 1. Supplies

| Rule | Check | Limit | Repair |
| --- | --- | --- | --- |
| Measure the resistance of every supply from source to load. A 62 mm way of 0.2 mm track is about 190 mΩ: 1 A loses 0.19 V on it. | `supply` | 50 mΩ, or 50 mV at the given amps (*own*) | `si_pi_fix --only supply` lays a wide second way (190 to about 30 mΩ on that example) |
| Tracks and vias must carry the current. | `ampacity` | 20 K rise, IPC-2221 | same |
| The input capacitor stands at the pin. A capacitor in the schematic can end up 40 mm away. | `cap_far` | 4 mm (*own*; follow the datasheet where it gives a distance) | new place, by its owner (`cap_owner.py`) |
| A capacitor stands at the chip it belongs to, not at another one on the same rail. | `cap_owner` | 5 mm (*own*) | state the owners, then `fast_place.py` |
| Every other small part stands at its owner too: divider at the feedback pin, inductor at the switch node, ESD part at its connector, series resistor at the driving end, light driver at its lights, switch on the way from host to connector. | `owner` | 5 to 20 mm by role, `owner.LIMITS` (*own*) | state the owners, then move the parts |
| A converter's switch node carries the full current, whatever its name. | `switch_node` | 20 mΩ from inductor to chip (*own*) | wider, shorter |
| A capacitor returns to the ground its chip uses (`AGND` or `GND`). | `cap_ground` | same net | re-net or move |
| A capacitor's or protection part's ground pad has a ground via beside it. | `cap_via`, `esd` | 2.0 / 1.5 mm (*own*) | `--only ground` |
| An exposed pad has vias to the plane. | `thermal` | 2 vias (*own*) | `--only thermal` |
| A supply track on the ground-plane layer cuts the plane. | `plane_cut` | 5 mm (*own*) | move it to an outer layer |
| Feedback divider at the feedback pin, sensed at the output capacitor; switch node short and off the other layers. | by hand | | |
| Two or more vias where a supply changes layer. | `ampacity` | | `--only supply` sets up to three |

**Droop.** `sim.supply()` reads path resistance, inductance and capacitors from the board, `sim.droop()` runs a load step in ngspice. The regulator's output resistance and crossover, the step and the capacitor derating are your assumptions. Print them beside the result and try a slow and a fast regulator (15 and 40 kHz, for example).

## 2. Signals

| Rule | Check | Limit | Repair |
| --- | --- | --- | --- |
| No foreign track in the plane under a fast line, also not a slow one: a backlight track under a USB pair removes the pair's return path. | `ref_void` | 1 mm | move the track |
| Where the plane under a line changes net, a capacitor or via joins the two planes. | `plane_change` | 2.5 mm (*own*) | add the capacitor |
| A layer change of a fast line has a ground via beside it. | `return_via` | 2.5 mm (*own*) | `--only return` |
| A pair goes no longer way than it must. One that is joined, equal and side by side can still have been sent round the board. | `pair_length`, `detour` for single fast lines | 100 mm, or 1.5 x the straight way + more than 15 mm (*own*; `pair_max_mm` per pair) | placement, then re-route |
| P and N equally long, measured from part to part including the ESD chip between them. | `pair_skew` | 0.5 mm (*own*; use the interface's figure) | `--only length` |
| P and N side by side all the way. | `pair_apart` | 5 mm (*own*) | re-route |
| Lines of a bus within the interface's spread, with the same number of vias. | `bus_spread`, `bus_vias` | per bus | `--only length` |
| Microphone, feedback and crystal lines away from clocks and data. | `parallel` | 3 plane heights over 5 mm | re-route |
| Long detours: twice the straight way and 25 mm more. | `detour` | (*own*) | re-route |
| Foreign vias at least 0.85 mm from a fast line (antipad plus three plane heights). | `VIA_KEEPOUTS` in the router | 0.85 mm | |
| Split grounds: 0.5 mm gap, one joint, no fence via within 1 mm of the split. | by hand | | |

Clocks of a few MHz get 2.5 times the limit for `ref_void`, `plane_change` and `return_via`.

Impedance: `python -m pcb_fast_route.sim --width 0.15 --gap 0.2 --h 0.21 --er 4.4`. It agrees with Hammerstad's formula within about 3 %. The fab's own calculator decides for an impedance-controlled order.

## 3. Circuit faults to rule out before layout (by hand)

Two faults on a finished board came from states nobody had listed. Write one row per state (switch on/off, USB in/out, neighbour board powered or not) and one column per rail, then ask for each row:

1. **Does an enable pin hang on a rail that something else can feed?** A powered neighbour drives its pins high, the unpowered chip's clamp diodes pass that to the rail, the rail enables the converter that powers the neighbour, and the board never switches off. Take the enable from the switch itself.
2. **Does a strap pin reach its level against the chip's internal resistor?** 470 kΩ up against 285 kΩ down gives 1.36 V from 3.6 V, below a 1.4 V threshold.
3. **What does an unpowered pin do to a strap?** Its clamp holds the net near 0.6 V. A strap that must work with the processor off may not touch a processor pin.
4. **Does an unpowered chip sit on a shared I2C bus?** It can hold the bus low.

An SMT solver (Z3) finds the first kind in seconds once pins and rails are written as booleans: ask whether `switch off, no USB, still on` can be satisfied. The model must be written by hand from the datasheets, so this repository describes the method and carries no code for it. ngspice then shows whether the latch holds with real leakage.

## 4. Making it

- Tracks and gaps 0.105 mm or more where the fab's limit is 0.10; vias 0.50 / 0.30 mm; no open via in a solder pad.
- Silkscreen 0.15 mm off pads and vias.
- Separate drill files for plated and unplated holes.
- KiCad gives a track the net of the via it touches when it saves. Check "track touches a foreign via" before saving, not after.
- Run DRC on the saved file and again with `--refill-zones`.
- Placement file: check angles against the assembler's preview, bottom side mirrored. A part whose pads look the same after half a turn passes every pad comparison, so look at its pin 1.
- Connector mouths face the board edge. Compare the footprint with the real part, mirrored parts above all.
- Unfitted parts leave the placement file; one bill-of-materials row per part number.
- Delete old fabrication archives, and let the export script refuse a board that fails `si_pi.gate()`.

## 5. Using the tools

```bash
python -m pcb_fast_route.si_pi init  board.kicad_pcb > si_pi.json   # then correct classes, supplies, amps, buses
python -m pcb_fast_route.si_pi check board.kicad_pcb si_pi.json
python -m pcb_fast_route.si_pi_fix   board.kicad_pcb si_pi.json -o fixed.kicad_pcb --only supply,return
kicad-cli pcb drc --refill-zones --save-board --severity-all fixed.kicad_pcb
python -m pcb_fast_route.si_pi check fixed.kicad_pcb si_pi.json
```

- `init` guesses net classes from names. Read its output; a net it does not know is not checked.
- An exception goes into `accept` as `"check key": "reason"`. An exception without a reason is ignored, and one that no longer occurs fails the check.
- Fill the zones before checking: the plane checks read filled copper.
- The repairs do not move parts or re-route. Length bumps need free room beside the line; without it the log says so and the lane has to be spread first.

### How far it was tested
- Verdicts agree with DeepPCB's published ones on six gates over 48 layouts each (`benchmarks/deeppcb.py`).
- Repairs of the layouts that fail there (`benchmarks/deeppcb_fix.py`): 30 of 30 exposed pads, 22 of 30 protection grounds, 7 of 31 DDR lanes, no new KiCad rule errors in any. The rest had no room.
- Everything is calculated. Nothing here replaces a measurement on the finished board.
