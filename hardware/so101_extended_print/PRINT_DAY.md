# Print day checklist (Supernode, 246 Cory Hall)

> **NOT READY TO PRINT (2026-11-20).** The material is now **PLA only on the Bambu X1 Carbon** (user decision), so every ASA-based number in this kit is out of date until #136 is done. Open problems are tracked in **#138**: the PLA recompute (#136), anti-tip finalised with margins (#61), fingertips (#137), the measured spring rate, the real board's dimensions (#5), structural follow-ups (#71) and document consistency. Nothing in this kit is final until those are closed with evidence.

> **STATUS: NOT final (see the warning above). Earlier pending items:**
> (1) the structural FEA PASS table ([#53](https://github.com/flhkl1/chess-bot/issues/53), `docs/STRUCTURAL_VERIFICATION.md`);
> (2) ~~the real-mesh grasp check for c7-f7 in the start position~~ **DONE 2026-11-18**: all 32 start-position pieces plan collision-free on the long arm with the pan axis >= max(100 mm, border + 50 mm) (IK sim, [#28](https://github.com/flhkl1/chess-bot/issues/28); `layout.recommended_gap()`, PR #62);
> (3) the measured spring rate (hang-weight test in the README section "Choosing and testing the spring").
> (4) the splice FE for the two-piece links (structural agent, [#53](https://github.com/flhkl1/chess-bot/issues/53)) before printing the two-piece version;
> (5) the anti-tip verification ([#61](https://github.com/flhkl1/chess-bot/issues/61)): the base hold-down below (4 corner M4 bolts into T-nuts/inserts; plain #8 screws are not enough, PR #66) is the current recommendation; a no-screw variant for demo tables and a free-base physics check are in progress, and the capacities are still assumptions until measured.
> (6) the bearing-type splice (8 x 3 mm steel dowel pins per link reamed to 3.0 mm) applies to the two-piece follower links; structural FE PASS if the holes are reamed to zero slop (issue #67). The leader-specific upright pieces are not used (the leader stays stock).
> **Until then, print only the fit gauges and ONE upper arm, and measure its fit and sag.**
>
> **THE LEADER STAYS STOCK (user decision, 2026-11-18): print the FOLLOWER only** (two long links, shoulder bracket with the spring strut, base plate; plus the spring). The leader keeps its stock links, clamping and servos; joint angles map 1:1 ([`docs/LEADER_STOCK.md`](../../docs/LEADER_STOCK.md), by the evidence agent, exists once its PR is merged). Leader-specific long and upright pieces: `stl/candidates/leader_long_not_used/`. The times and grams below are for ONE arm (about half of the earlier numbers).
>
> **PRINTER CHOICE:** the one-piece long links fit only the Bambu X1C, diagonally. The **two-piece (spliced) links** (`slicer/<printer>/6_split_*.3mf`, `stl/split/`) fit a Prusa MK3S+ straight (and any bed of at least 180 mm), at the cost of 1 h 15 m and about 15 g more per link on the X1C and 8 bolts and 8 nyloc nuts per link (`README.md`, "Two-piece links"). Choose **one-piece on the X1C** (stiffer; preferred if the splice FE in #53 says so) **or two-piece on the MK3S+/any 210 mm bed**; do not mix: all four links of a robot pair should be the same kind.
>
> **FINAL size (57 mm study with board borders, #31 / PR #52, 2026-11-18): the "long" arm, upper arm stock +140 mm and forearm stock +150 mm, one arm, the same 6 joints** (upper arm 282.2 mm, forearm 280.7 mm), **follower only**.
> Reason: every square at 15 degrees tilt or less on 57 mm squares with a 40-50 mm board border (the pan axis must stand 75-100 mm from the playing area); +125 mm fell 1-2 mm short there. The +125 mm files are kept as `stl/candidates/long125/` for a border of 30 mm or less.
> **Print the FOREARM first, in ASA, as the warp test (shortest long plate); then the upper arm, check the servo fit and the spring ear, measure sag, then print the rest.** Material: ASA on the X1C (user decision 2026-11-18), see `MATERIALS.md` and `docs/USER_CHECKLIST.md`; confirm with Supernode that ASA is allowed (styrene fumes) before print day; PLA fallback sets exist for both printers (log the pocket-wall temperature, reprint in ASA if above 50 C).

One page. Times are OrcaSlicer estimates for the **Bambu X1C** (not measured). Details: `PRINT_SETTINGS.md`, `SUPERNODE.md`, `LEADER.md` (the leader stays stock), `VERIFY.md`, and the spring/base-plate/shopping section of `README.md`.
The follower needs the long links, a **reprinted shoulder bracket with the spring strut**, and a spring, so there are two print sessions (the leader is not printed).

## Before the day (do once)

- [ ] Supernode membership: enrol in the bCourses course (https://bcourses.berkeley.edu/enroll/CB6KLT), follow the lab-member steps, attend the **in-person safety training**, and the **fabrication training** (3D printers).
- [ ] Email supernode@lists.berkeley.edu (draft in `SUPERNODE.md`): filament available? booking? may a print run while you wait? Say it is four prints of 3.5-5.5 h each.
- [ ] **One-piece long plates print only on the Bambu X1C** (neither fits the MK3S+); on the MK3S+ print the two-piece links (below). Ask whether the X1C can be booked for several sessions; otherwise use a print service (see "If a print fails").
- [ ] Copy this folder to a USB stick: at minimum `stl/long_arm/`, `stl/springs/`, `stl/optional/wrist_hexnut_camera_mount.stl`, `upstream/SO-ARM100/STL/Gauges/`, `slicer/bambu_x1c/`, `PRINT_SETTINGS.md`.
- [ ] Order the spring pack, the two 12 V 5 A supplies, plywood, M4 x 40 bolts, O12 washers and nuts (or M4 T-nuts), M5 T-nuts and M5 x 30 bolts (shopping list in `README.md`) and **test the springs** (hang-weight test) before the arm is finished.

## Bring

- [ ] **1 kg spool of PLA** (dry; PLA+ is what upstream tested). Everything below needs about 370 g, so one spool is enough with plenty of margin for failures. Do not count on Supernode having filament.
- [ ] USB stick with the files above; a laptop with OrcaSlicer or Bambu Studio (free) as backup; your CalNet login and keycard.
- [ ] **One STS3215 servo** (for the fit gauge), flush cutters, hobby knife, pliers, 2.0 / 2.5 / 3.0 mm drill bits (or a pin vise), sandpaper, isopropyl wipes, a ruler or calipers.
- [ ] A bag for parts (nothing may stay on tables overnight). Label parts as you go.

## Print order (X1C, ASA, one plate each; the long links are 281-282 mm and sit diagonally on the bed)

Projects: `slicer/bambu_x1c_projects/ASA/` (open in Bambu Studio or OrcaSlicer; Bambu ASA profile, textured PEI, **door closed**, 5 mm brim, per-region modifier volumes, tree supports 45 deg). Times and grams are OrcaSlicer estimates (`slicer/projects_estimates.json`), not measured. **Get Supernode's OK for ASA first** (`docs/USER_CHECKLIST.md` section 0). Dry the spool 8 h at 80 C.

| Session | # | Plate | Time | Filament | Check before moving on |
| --- | --- | --- | --- | --- | --- |
| 1 | 1 | `0_fit_gauges` (ASA; ASA shrinks more than PLA) | 25 m | 11 g | servo fits `Gauge_0` snug (firm hand pressure, no rattle); if not, change hole compensation (`PRINT_SETTINGS.md`) |
| 1 | 2 | `1_forearm_plus150` (follower forearm, 281 mm) **the warp test: print this first** | 4 h 38 m | 95 g | no corner lift, no layer splitting, pockets and horn holes clean. If it warps: stop, fix drying / brim / door, or fall back to the PLA set |
| 2 | 3 | `1_upper_arm_plus140` (follower upper arm **with the spring ear**, 282 mm) | 7 h 39 m | 141 g | stay for the first layers; pockets, horn holes, the octagon pins (not stringy), then dry-fit and measure sag (T1) |
| 2 | 4 | `1_shoulder_bracket_springpost` (replaces the stock `Rotation_Pitch`; holds the shoulder servo continuously) | 3 h 11 m | 66 g | strut flat in the layers, pin vertical |
| 2 | 5 | `8_cclamp_shoes` (two shoes, **DEFAULT base hold-down**: your two C-clamps on the base's rear side ears, `docs/USER_CHECKLIST.md` section 3 and `docs/ANTI_TIP.md`; PROVISIONAL until test T11) | 0 h 42 m | 24 g (both shoes) | dry-fit with the clamp; the earlier all-printed frame FAILED its FE and is withdrawn. Alternative: `7_base_ring_hybrid` + four stainless toe clamps (1 h 45 m, 51 g) |
| 2 | 6 | `2_wrist_camera_mount` (PLA, default print: our code #30 assumes it) | 31 m | 14 g | |

Totals (follower, ASA): 17 h 37 m and 364 g for gauges, forearm, upper arm, bracket and frame; 18 h 08 m and 378 g with the wrist mount. (The 40% infill modifier over the long spans adds about 1 h 10 m and 8 g to the forearm and 2 h 20 m and 8 g to the upper arm for 18-20% less link rotation, see `MATERIALS.md` section 4; to skip it, delete the "span stiffness" modifier in Bambu Studio's object list.) **PLA fallback (bring-up, X1C):** `slicer/bambu_x1c_projects/PLA/` (forearm 4 h 38 m / 118 g, upper arm 7 h 24 m / 174 g, bracket 3 h 08 m / 81 g, frame 1 h 43 m / 49 g); **log the pocket-wall temperature (T7) and reprint in ASA if it exceeds 50 C.** **MK3S+ (PLA, two-piece links):** `slicer/prusa_mk3s_projects/PLA/` (see `slicer/projects_estimates.json`; piece B of the upper arm is 13 h 25 m with the modifiers: expect to print one piece per session).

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
2. **The leader stays STOCK** (user, 2026-11-18): no long links, no spring, stock clamping; joint angles map 1:1 (`docs/LEADER_STOCK.md`). The follower is the only printed arm.
3. **12 V servos: answered, no servo purchase** (the follower's six servos are 12 V STS3215, 30 kg*cm; user: "I have all 12V servos for everything"). One 12 V, 5 A or higher supply and the Waveshare adapter (9-12.6 V) for the follower; the leader keeps its own stock servos, board and 5 V supply (never put 12 V on its bus).
4. **Spring:** one, for the follower, spec in `README.md` (0.306 N/mm, 70 mm free length, rated for 40 N and 180 mm extended); printed anchors included; the spring must be **tested** before use.
5. **Wrist camera mount:** default print. **Overhead mount parts:** not needed.
6. **Material:** PLA for the links (FEA: safety factor at least 12 on strength); PETG only for small parts near hot servos.
7. **Base plate:** cut 250 x 250 x 12 mm plywood, pan axis 45 mm from its front edge (drawing in `drawings/`), **held down at its four corners: M4 T-nut or insert in an 18 mm bench board, M4 x 40 bolt, O12 washer (plain #8 screws are not enough; clamps alone are not allowed)**; pan axis 100 mm from the nearest board edge; stability spec in `README.md` section 4 and `docs/ANTI_TIP.md` (PR #66).

## If you print the two-piece follower links (MK3S+ or any bed of at least 180 mm)

Per link: piece A, piece B, one splice-plate print (`slicer/<printer>/6_split_{upper,forearm}_{A,B,plates}.3mf`); the shoulder bracket with the spring strut is unchanged (3 h 28 m on the X1C, 8 h 15 m on the MK3S+). Print piece B of the upper arm (the one with the spring ear) first, then fit the splice on that link before printing the rest. **The splice is bearing-type (issue #67): bring, per link, 8 x M3 x 20 mm socket cap screws, 8 M3 nyloc nuts and 8 x 3 mm steel dowel pins (16 of each for the two follower links), a 2.5 mm hex key and a 3.0 mm drill bit in a pin vise** (shopping list in `BOM.md`; assembly, reaming and the re-torque step in `ASSEMBLY.md`).

| Plate (3MF) | X1C | MK3S+ |
| --- | --- | --- |
| `6_split_upper_A` | 2 h 36 m, 60 g | 6 h 12 m, 57 g |
| `6_split_upper_B` | 3 h 20 m, 89 g | 8 h 03 m, 85 g |
| `6_split_upper_plates` | 1 h 13 m, 30 g | 2 h 34 m, 29 g |
| `6_split_forearm_A` | 2 h 06 m, 52 g | 5 h 05 m, 50 g |
| `6_split_forearm_B` | 1 h 53 m, 50 g | 4 h 39 m, 48 g |
| `6_split_forearm_plates` | 0 h 53 m, 19 g | 1 h 54 m, 18 g |

Per link: upper arm X1C 7 h 09 m, 179 g, MK3S+ 16 h 49 m, 171 g; forearm X1C 4 h 52 m, 121 g, MK3S+ 11 h 38 m, 116 g. OrcaSlicer estimates, not measured. If a splice FE or a real test says the splice is too soft, print the one-piece links on the X1C.
