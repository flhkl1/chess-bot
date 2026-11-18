# Print day checklist (Supernode, 246 Cory Hall)

> **STATUS: Design final. Pending before printing everything:**
> (1) the structural FEA PASS table ([#53](https://github.com/flhkl1/chess-bot/issues/53), `docs/STRUCTURAL_VERIFICATION.md`);
> (2) the real-mesh grasp check for c7-f7 in the start position (IK sim, [#28](https://github.com/flhkl1/chess-bot/issues/28));
> (3) the measured spring rate (hang-weight test in the README section "Choosing and testing the spring").
> **Until then, print only the fit gauges and ONE upper arm, and measure its fit and sag.**
>
> **FINAL size (57 mm study with board borders, #31 / PR #52, 2026-11-18): the "long" arm, upper arm stock +140 mm and forearm stock +150 mm, one arm, the same 6 joints** (upper arm 282.2 mm, forearm 280.7 mm), follower and leader **identical**.
> Reason: every square at 15 degrees tilt or less on 57 mm squares with a 40-50 mm board border (the pan axis must stand 75-100 mm from the playing area); +125 mm fell 1-2 mm short there. The +125 mm files are kept as `stl/candidates/long125/` for a border of 30 mm or less.
> **Print ONE link first (the upper arm), check the servo fit and the spring ear, measure sag, then print the rest.**

One page. Times are OrcaSlicer estimates for the **Bambu X1C** (not measured). Details: `PRINT_SETTINGS.md`, `SUPERNODE.md`, `LEADER.md`, `VERIFY.md`, and the spring/base-plate/shopping section of `README.md`.
Both arms need the long links, a **reprinted shoulder bracket with the spring strut**, and a spring, so there are four print sessions.

## Before the day (do once)

- [ ] Supernode membership: enrol in the bCourses course (https://bcourses.berkeley.edu/enroll/CB6KLT), follow the lab-member steps, attend the **in-person safety training**, and the **fabrication training** (3D printers).
- [ ] Email supernode@lists.berkeley.edu (draft in `SUPERNODE.md`): filament available? booking? may a print run while you wait? Say it is eight prints of 3.5-5.5 h each.
- [ ] **The long plates print only on the Bambu X1C** (neither fits the MK3S+). Ask whether the X1C can be booked for several sessions; otherwise use a print service (see "If a print fails").
- [ ] Copy this folder to a USB stick: at minimum `stl/long_arm/`, `stl/springs/`, `stl/optional/wrist_hexnut_camera_mount.stl`, `upstream/SO-ARM100/STL/Gauges/`, `slicer/bambu_x1c/`, `PRINT_SETTINGS.md`.
- [ ] Order the spring pack, the two 12 V 5 A supplies, plywood, clamps and M5 bolts (shopping list in `README.md`) and **test the springs** (hang-weight test) before the arm is finished.

## Bring

- [ ] **1 kg spool of PLA** (dry; PLA+ is what upstream tested). Everything below needs about 670 g, so one spool is enough with room for one failure. Do not count on Supernode having filament.
- [ ] USB stick with the files above; a laptop with OrcaSlicer or Bambu Studio (free) as backup; your CalNet login and keycard.
- [ ] **One STS3215 servo** (for the fit gauge), flush cutters, hobby knife, pliers, 2.0 / 2.5 / 3.0 mm drill bits (or a pin vise), sandpaper, isopropyl wipes, a ruler or calipers.
- [ ] A bag for parts (nothing may stay on tables overnight). Label parts "F" (follower) or "L" (leader).

## Print order (X1C, one plate each; the long links are 281-282 mm and sit diagonally on the bed)

| Session | # | Plate (3MF, `slicer/bambu_x1c/`) | Time | Filament | Check before moving on |
| --- | --- | --- | --- | --- | --- |
| 1 | 1 | `0_fit_gauges` | 24 m | 14 g | servo fits `Gauge_0` snug (firm hand pressure, no rattle); if not, change hole compensation (`PRINT_SETTINGS.md`) |
| 1 | 2 | `1_upper_arm_plus140` (follower upper arm **with the spring ear**, 282 mm) | **5 h 07 m** | 135 g | **print this first.** Stay for the first layers. Check the servo pockets, the horn holes, the ear (no stringing in the pin), then dry-fit and measure sag |
| 2 | 3 | `1_forearm_plus150` (follower forearm, 281 mm, thin two-rail span) | 3 h 27 m | 103 g | fit checks |
| 2 | 4 | `1_shoulder_bracket_springpost` (follower shoulder bracket with the spring strut) | 3 h 28 m | 80 g | replaces the stock `Rotation_Pitch`; strut flat in the layers, pin vertical |
| 2 | 5 | `2_wrist_camera_mount` (default print: our code #30 assumes it) | 31 m | 14 g | |
| 3 | 6 | `1_upper_arm_plus140` again (**leader**) | 5 h 07 m | 135 g | |
| 4 | 7 | `1_forearm_plus150` again (**leader**) | 3 h 27 m | 103 g | |
| 4 | 8 | `1_shoulder_bracket_springpost` again (**leader**) | 3 h 28 m | 80 g | |

Totals: per arm 12 h 02 m and 318 g; both arms 24 h 04 m and 636 g, plus gauges and wrist mount (about 55 m and 28 g). If the first upper arm does not fit or sags too much, **stop**, change the settings (or the cut, `LENGTHENING.md`), and reprint before printing the others.

## Sag check on the first link

With the upper arm on the shoulder and the follower powered (or by hand), hold it horizontal and see how much the plate tip drops. The study's FEA says about 1.4 mm plate-tip deflection at 3 g for a stock-section upper arm (about 1.7 mm of TCP droop at 1 g for the whole arm). If you see several millimetres, report it before printing the other links.

## At the printer

1. Open the door / take the lid off (PLA). Clean textured PEI plate (no touching the print surface); load the spool, set the filament type to PLA.
2. Load the 3MF in OrcaSlicer/Bambu Studio on the Fabrication PC; confirm printer = X1C 0.4 nozzle, filament = PLA, supports on (tree, 45 degrees), 4 walls, 20% gyroid. The links sit diagonally on the bed: leave them as arranged. Slice, send.
3. Watch the first layers. Take a photo of the plate before you leave the room.
4. When done: let the plate cool, remove the parts, clean the plate, put the filament back, take everything with you.

## If a print fails

- **Not sticking / corner lifting in the first minutes:** stop, wash the plate with dish soap, retry; add a 5 mm brim (long diagonal parts lift easily).
- **Spaghetti or part knocked off mid-print:** stop; reprint only that part (3.5-5.5 h).
- **Supports fused into the servo pocket or around the spring pin:** cut out with flush cutters, finish with a knife and a drill bit by hand. Do not force a servo in. Do not bend the pin: it holds the spring.
- **Fit gauge says tight/loose:** that is a setting change (hole compensation), not a failed print.
- **X1C busy or broken:** neither long plate fits the Prusa MK3S+ (the arm agent puts its limit at about 262 mm; Orca arranged the forearm, not the upper arm). They need a bed of at least 256 mm (another X1C/P1S/similar) or a print service: https://github.com/TheRobotStudio/SO-ARM100/blob/main/3DPRINT.md (Craftcloud, PCBWay); upload `stl/long_arm/*.stl` and `stl/springs/Rotation_Pitch_SO101_springpost.stl` (order 2 of each). A split link with a designed joint does not exist yet.

## Decisions

1. **Size: decided** (long arm, upper arm stock +140 mm and forearm stock +150 mm, one arm; no rail, no second station). The user can still choose +125 (`stl/candidates/long125/`) if the board border is 30 mm or less.
2. **Leader: the same long links, REQUIRED** (user).
3. **12 V servos: answered, no servo purchase.** Assumption (user, 2026-11-17): "I have all 12V servos for everything", read as the leader too. Two supplies of 12 V, 5 A or more; Waveshare adapter (9-12.6 V) for both.
4. **Springs:** one per arm, spec in `README.md` (0.306 N/mm, 70 mm free length, rated for 40 N and 180 mm extended); printed anchors included; the spring must be **tested** before use.
5. **Wrist camera mount:** default print. **Overhead mount parts:** not needed.
6. **Material:** PLA for the links (FEA: safety factor at least 12 on strength); PETG only for small parts near hot servos.
7. **Base plate:** cut 250 x 250 x 12 mm plywood, pan axis 45 mm from its front edge (drawing in `drawings/`); the arm agent's stability study allows and needs the off-centre axis: two clamps of at least 100 N each plus 4 x M4 bolts; the front edge is 68 mm from the playing area, 17 mm clear of a 51 mm border.
