# Print day checklist (Supernode, 246 Cory Hall)

> **The hold is lifted. FINAL size (57 mm study, #31 / PR #44, 2026-11-18): the "long" arm, stock +125 mm per link, one arm, the same 6 joints.**
> Every square at 15 degrees tilt or less for 57 mm squares (59 mm limit; the minimum is +250 mm over stock in total). Follower and leader get **identical** links.
> **Print ONE link first (the upper arm), check the servo fit and measure the sag, then print the rest.**

One page. Times are OrcaSlicer estimates for the **Bambu X1C** (not measured). Details: `PRINT_SETTINGS.md`, `SUPERNODE.md`, `LEADER.md`, `LENGTHENING.md`.
Both arms need the long links, so there are two print sessions.

## Before the day (do once)

- [ ] Supernode membership: enrol in the bCourses course (https://bcourses.berkeley.edu/enroll/CB6KLT), follow the lab-member steps, attend the **in-person safety training**, and the **fabrication training** (3D printers).
- [ ] Email supernode@lists.berkeley.edu (draft in `SUPERNODE.md`): filament available? booking? may a print run while you wait? Say it is four prints of 3-4 h each.
- [ ] Copy this folder to a USB stick: at minimum `stl/long_arm/`, `stl/optional/wrist_hexnut_camera_mount.stl`, `upstream/SO-ARM100/STL/Gauges/`, `slicer/bambu_x1c/`, `slicer/prusa_mk3s/`, `PRINT_SETTINGS.md`.
- [ ] Decide the open questions (below) so you do not decide at the printer.

## Bring

- [ ] **1 kg spool of PLA** (dry; PLA+ is what upstream tested). Everything below needs about 470 g, so one spool is enough, with margin for one failure. Do not count on Supernode having filament.
- [ ] USB stick with the files above; a laptop with OrcaSlicer or Bambu Studio (free) as backup; your CalNet login and keycard.
- [ ] **One STS3215 servo** (for the fit gauge) and, ideally, the arms' servos and screws.
- [ ] Flush cutters, hobby knife, small pliers, 2.0 / 2.5 / 3.0 mm drill bits (or a pin vise), sandpaper, isopropyl wipes, a ruler/calipers.
- [ ] A bag for parts (nothing may stay on tables overnight).

## Print order (X1C, one plate = one link, links are 256-267 mm so two do not share a bed)

| Session | # | Plate (3MF, `slicer/bambu_x1c/`) | Time | Filament | Check before moving on |
| --- | --- | --- | --- | --- | --- |
| 1 | 1 | `0_fit_gauges` | 24 m | 14 g | the servo fits `Gauge_0` snug (firm hand pressure, no rattle). If not, change hole compensation (`PRINT_SETTINGS.md`) and reprint. |
| 1 | 2 | `1_upper_arm_plus125` (follower upper arm, 267 mm, **stock-section span**) | **4 h 15 m** | 119 g | **Print this one first.** Stay for the first layers. When done: servo fit in the pockets, horn holes, then mount it and measure sag (below). |
| 1 | 3 | `1_forearm_plus125` (follower forearm, 256 mm, thin two-rail span) | 3 h 10 m | 94 g | same fit checks |
| 1 | 4 | `2_wrist_camera_mount` (default print: our wrist-camera code #30 assumes it) | 31 m | 14 g | |
| 2 | 5 | `1_upper_arm_plus125` again (**leader**) | 4 h 15 m | 119 g | same file, print again |
| 2 | 6 | `1_forearm_plus125` again (**leader**) | 3 h 10 m | 94 g | |

Session 1 is about 8 h 20 m (241 g); session 2 is 7 h 25 m (213 g); both about 15 h 45 m and 454 g. Label every part "F" or "L" as it comes off.
If the first link does not fit or sags too much, **stop**: change settings (or the cut, `LENGTHENING.md`) and reprint before printing the other three.

## Sag check on the first link (after the upper arm is on the shoulder)

Hold the arm horizontal with the servos powered (follower) or by hand and note how much the plate tip drops under the weight of the arm; compare with the FEA (#31): about 1.4 mm plate-tip deflection at 3 g for the stock-section upper arm, so roughly 1.7 mm of TCP droop at 1 g for the whole arm. If you see several millimetres, report it before printing the rest.

## At the printer

1. Open the door / take the lid off (PLA). Textured PEI plate clean (no touching the print surface); load the spool, set the filament type to PLA.
2. Load the 3MF in OrcaSlicer/Bambu Studio on the Fabrication PC; confirm printer = X1C 0.4 nozzle, filament = PLA, supports on (tree, 45 degrees), 4 walls, 20% gyroid. The part sits diagonally on the bed: leave it as arranged. Slice, send.
3. Watch the first layers. Take a photo of the plate before you leave the room.
4. When done: let the plate cool, remove the parts, clean the plate, put the filament back, take everything with you.

## If a print fails

- **Not sticking / corner lifting in the first minutes:** stop, wash the plate with dish soap, retry; add a 5 mm brim (long diagonal parts lift more easily).
- **Spaghetti or part knocked off mid-print:** stop; one link is 3-4 h. Reprint only that link.
- **Supports fused into the servo pocket:** cut out with flush cutters, finish with a knife and a drill bit by hand. Do not force a servo in.
- **Fit gauge says tight/loose:** that is a setting change (hole compensation), not a failed print.
- **X1C busy or broken:** the Prusa MK3S+ (`slicer/prusa_mk3s/`) fits the 267 mm link only diagonally and takes about 10 h 46 m (upper) and 8 h 25 m (forearm) per link: avoid unless needed.
- **Supernode cannot print it at all:** upstream lists printing services (Craftcloud, PCBWay): https://github.com/TheRobotStudio/SO-ARM100/blob/main/3DPRINT.md ; upload `stl/long_arm/*.stl` (order 2 of each).

## Decisions

1. **Size: decided** (long arm, stock +125 mm per link, one arm; no rail, no second station).
2. **Leader: long links too, REQUIRED** (user). Both arms need a **shoulder gravity spring** (`LEADER.md`, `BOM.md`).
3. **12 V servos: answered, no servo purchase.** Assumption (user, 2026-11-17): "I have all 12V servos for everything", read as the leader too. Both buses at 12 V, 5 A+ supply per arm.
4. **Wrist camera mount:** default print (31 min); our wrist-camera code (#30) assumes the hex-nut mount.
5. **Overhead mount parts:** not needed (existing overhead camera kept, existing diagonal camera added).
6. **Material:** PLA for the links (FEA: safety factor >= 12 on strength). PETG only for small parts near hot servos (`PRINT_SETTINGS.md`). Say so if you would rather have PETG everywhere; it is 1.6x more flexible, so it is not recommended for the links.
7. **Still to design (not in this kit):** the shoulder spring brackets, the 250 x 250 x 12 mm base plate and its clamps. Say if you want printed anchor points designed.
