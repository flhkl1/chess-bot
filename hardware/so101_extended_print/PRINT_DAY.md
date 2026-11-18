# Print day checklist (Supernode, 246 Cory Hall)

One page. Times are OrcaSlicer estimates for the **Bambu X1C** (not measured). Details: `PRINT_SETTINGS.md`, `SUPERNODE.md`.

## Before the day (do once)

- [ ] Supernode membership: enrol in the bCourses course (https://bcourses.berkeley.edu/enroll/CB6KLT), follow the lab-member steps, attend the **in-person safety training**, and the **fabrication training** (3D printers).
- [ ] Email supernode@lists.berkeley.edu (draft in `SUPERNODE.md`): filament available? booking? may a print run while you wait?
- [ ] Copy this folder to a USB stick: at minimum `stl/new_extended/`, `stl/optional/wrist_hexnut_camera_mount.stl`, `upstream/SO-ARM100/STL/Gauges/`, `slicer/bambu_x1c/`, `slicer/prusa_mk3s/`, and `PRINT_SETTINGS.md`.
- [ ] Decide the open questions (below) so you do not decide at the printer.

## Bring

- [ ] **1 kg spool of PLA** (dry; PLA+ is what upstream tested). Do not count on Supernode having filament.
- [ ] USB stick with the files above; a laptop with OrcaSlicer or Bambu Studio (free) as backup; your CalNet login and keycard.
- [ ] **One STS3215 servo** (for the fit gauge) and, ideally, the old arm's servos and screws.
- [ ] Flush cutters, hobby knife, small pliers, 2.0 / 2.5 / 3.0 mm drill bits (or a pin vise), sandpaper, isopropyl wipes.
- [ ] A bag for parts (nothing may stay on tables overnight).

## Print order (X1C, one plate each, ~6 h total)

| # | Plate (3MF) | Time | Filament | Check before moving on |
| --- | --- | --- | --- | --- |
| 1 | `0_fit_gauges` | 23 m | 14 g | the servo fits `Gauge_0` snug (firm hand pressure, no rattle). If not, change hole compensation (`PRINT_SETTINGS.md`) and reprint. Do not continue until it fits. |
| 2 | `1_extended_links` (upper arm + forearm) | **5 h 31 m** | 155 g | stay for the first layers (~10 min): corners down, no stringing; first layer not squished or lifting. |
| 3 | `2_wrist_camera_mount` (default print: our wrist-camera code #30 assumes it) | 31 m | 14 g | |
| 4 | `1_extended_links` again, for the **leader arm** (#31 recommends an extended leader) | 5 h 31 m | 155 g | same checks; can be a second session. Skip if you decide to keep the leader stock. |

Total with all three (one arm): about 6 h 25 m, ~185 g; with the leader links about 11 h 56 m, ~340 g. If you want less risk of losing everything to one failure, print the two links as **two jobs**: upper arm 2 h 56 m, forearm 2 h 35 m.

## At the printer

1. Open the door / take the lid off (PLA). Textured PEI plate clean (no touching the print surface); load the spool, set the filament type to PLA.
2. Load the 3MF in OrcaSlicer/Bambu Studio on the Fabrication PC; confirm printer = X1C 0.4 nozzle, filament = PLA, supports on (tree, 45 degrees), 4 walls, 20% gyroid. Slice, send.
3. Watch the first layers. Take a photo of the plate before you leave the room.
4. When done: let the plate cool, remove the parts, clean the plate, put the filament back, take everything with you.

## If a print fails

- **Not sticking / corner lifting in the first minutes:** stop, wash the plate with dish soap, retry; add a 5 mm brim.
- **Spaghetti or part knocked off mid-print:** stop; one link = 2.5-3 h, so reprint only that link. Do not restart a 5 h job you cannot finish before you must leave.
- **Supports fused into the servo pocket:** cut out with flush cutters, finish with a knife and a drill bit by hand. Do not force a servo in.
- **Fit gauge says tight/loose:** that is a setting change (hole compensation), not a failed print; reprint the gauge first.
- **X1C busy or broken:** use the Prusa MK3S+ with `slicer/prusa_mk3s/` (one link per session, ~7 h each).
- **Supernode cannot print it at all:** upstream lists printing services (Craftcloud, PCBWay): https://github.com/TheRobotStudio/SO-ARM100/blob/main/3DPRINT.md ; upload `stl/new_extended/*.stl`.

## Decisions for you before print day

1. **Arm choice (#31)**: decided, **Extended** (6-DoF keeps stock lengths and adds no reach). This kit is final for that arm; the 6-DoF files stay in `upstream/` only.
2. **Extended leader too?** #31 recommends yes (the leader must match for joint-space teleop to feel right). It is the same two links again: +5 h 31 m, +155 g. Whole list for both arms is then about 11 h 50 m and 340 g on the X1C, so plan two sessions. Default in this kit: yes; tell us if you want to skip it.
3. **Wrist camera mount**: default print (31 min); our wrist-camera code (#30) assumes the hex-nut mount.
4. **Overhead mount parts**: not needed (the user keeps the existing overhead camera and adds the existing diagonal camera); STLs are in `stl/optional/` as an appendix only.
5. **12 V servos** for shoulder_lift and elbow_flex (recommended by #31, see `BOM.md`): yes or no? Needs the board to accept 12 V.
6. **Material**: PLA by default. Say so if you would rather have PETG (tougher, less stiff).
