# Print settings

Two sources: **upstream's tested settings** (SO-ARM100 README, "Printing the Parts") and **our additions** for the two long links.
The `slicer/*/*.3mf` projects already contain these settings (OrcaSlicer 2.5.1); they were not test-printed by us.

## Settings for every part

| Setting | Value | Why / source |
| --- | --- | --- |
| Material | **PLA only (user decision 2026-11-20; PLA+ is what upstream tested)** | PLA is stiffer than PETG, which matters for 280 mm levers. **Heat is NOT a non-issue:** a servo case reaches 60-70 C near stall and PLA softens at 54-57 C, so the pocket wall must stay below 45 C (test T7, hard gate, `docs/USER_CHECKLIST.md`), and PLA creeps under the constant spring load (T5). No fallback plastic. |
| Nozzle | 0.4 mm (both Supernode printers) | Upstream: 0.4 mm at 0.2 mm layers, or 0.6 mm at 0.4 mm |
| Layer height | **0.20 mm** | upstream |
| Walls / perimeters | **4** (upstream does not say; Orca default is 2) | Our addition. The screw bosses and servo pockets are thin; 4 walls make them solid. Costs a little filament. |
| Top / bottom layers | slicer default (5 top at 0.2 mm) | |
| Infill | **20%, gyroid** for the two long links; 15% is fine for the rest | Upstream: 15%. We went to 20% on the links because they carry the servos at the end of a longer lever. Hex-nut camera mount: **40%** (its own README) |
| Supports | **Yes, tree (Orca "tree(auto)"), overhang threshold 45 degrees, support everywhere (not just build plate)**. In PrusaSlicer: Supports on, "Everywhere", threshold 45 | Upstream: "supports everywhere but ignore slopes greater than 45 degrees to the horizontal" |
| Supports in screw holes | **None in the horizontal screw holes** | Upstream: "no supports in the screw holes with horizontal axes". The CLI cannot do this for you. In the slicer paint a support blocker over each small horizontal hole, or clear the holes afterwards with a 2.5 mm drill bit by hand. |
| Brim | **auto, 5 mm in the packed projects** (the tree supports get a brim; keep every brim inside the bed, `tools/verify_packed_plates.py`) | big flat first layer. If a corner lifts (PLA, cold bed, draught), add a 5 mm brim. |
| PETG / ASA / CF-nylon | **not used** (user decision 2026-11-20: PLA only); the study that compared them is `MATERIALS.md` (history) | - |
| Orientation | as in `stl/` (the renders in `results/print_kit/feh/`), already on the bed | Stock parts: orientation taken from upstream's own print file. Long links: laid flat on the 24.5 mm face; our script picked the face with the least overhang. |
| Bed adhesion | X1C textured PEI: nothing. MK3S+ smooth sheet: thin glue stick (upstream suggests it) | |
| Cooling / speed | printer defaults for PLA | |

## Bambu Lab X1C at Supernode

- Open the front door and take the lid off for PLA (an enclosed hot chamber can soften and warp PLA; tree supports need clean cooling).
- Hardened-steel 0.4 mm nozzle, fine for PLA.
- Easiest route: open `slicer/bambu_x1c/1_upper_arm_plus140.3mf` (and `1_forearm_plus150.3mf`) in OrcaSlicer (or Bambu Studio) on the Fabrication PC, check that the profile says X1C 0.4 nozzle and PLA, slice again, send.
  If Bambu Studio complains about the Orca 3MF, import `stl/long_arm/*.stl` instead and apply the table above.
- AMS is not needed. Single filament: use the external spool holder, or a spool in AMS slot 1 (you must tell the printer the filament type).

## Prusa MK3S+ at Supernode (fallback)

- 250 x 210 mm bed: both long links fit on one plate (see the 3MF) but it takes ~14 h in Orca's estimate. Print one link per session instead.
- If PrusaSlicer is on the Fabrication PC, import the STLs and use profile "0.20mm QUALITY @MK3S" with the table above.

## Press-fit servo pockets: test first

STS3215 servos are a press fit in the pockets. Printers differ by +/-0.1 mm, which decides between "falls out" and "cracks the part".

1. Print `Gauge_0.STL` and `Gauge_tight_1.STL` (23 min together on the X1C). They are from SO-ARM100's `STL/Gauges/`.
2. Try the servo (any STS3215; you have them) in gauge 0. Upstream's wanted fit is the one in [their video](https://youtu.be/dss8E3DG2rA): snug, goes in with firm hand pressure, does not rattle.
3. **Too tight (needs a hammer):** in the slicer set "horizontal expansion" / "XY hole compensation" to +0.05 to +0.10 mm (Orca: *Precision > X-Y hole compensation*; PrusaSlicer: *XY size compensation* negative), or lower "initial layer horizontal expansion" to -0.1 mm for elephant-foot. Re-print gauge 0.
4. **Too loose:** the opposite sign. Try gauge "tight" to see which side you are on.
5. Only then print the real links. (This is general slicer practice, not something we measured; the offsets above are starting values.)

## Warping / tolerance notes

- The links are 281-282 mm of flat PLA, laid diagonally on the bed: expect a tiny curl at the ends on a cold or dirty plate. Wash the plate with dish soap and water, dry it, and do not touch the print area.
- Pockets print slightly small and holes slightly small in most FDM: the screw holes may need a quick pass with a 2.0 / 3.0 mm drill bit by hand.
- Remove supports from the servo pocket and the cable tunnel with flush cutters, and test-fit a servo before assembling anything else.
- Do not sand the servo pockets until after the gauge test says they need it.
