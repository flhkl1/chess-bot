# Print day checklist (Supernode, 246 Cory Hall): PROTOTYPE print, PLA, Bambu X1 Carbon

> **NOT READY TO PRINT THE FINAL KIT (2026-11-21).** Open problems are tracked in **#138**: the PLA recompute (#136: masses, FE, creep, heat, spring), anti-tip with margins and the real hold-down test (#61, T11), the slim fingertips (#137), the measured spring rate, the real board's dimensions (#5), the structural follow-ups (#71) and the long arm's elbow margin (#141).
> **What IS allowed: the PROTOTYPE print of #140**, a learning print whose job is to find the expected failure points on real hardware early. Nothing printed from this page is "final".
>
> **Decisions (user, 2026-11-20): printer = Bambu Lab X1 Carbon, material = PLA only** (ASA is dropped; the ASA study in `MATERIALS.md` is history). **Follower only** (the leader stays stock, `docs/LEADER_STOCK.md`). **One-piece links on the X1C are the default**; the two-piece (spliced) links, the MK3S+ files and the splice hardware are **UNUSED** (kept in the repo, not on any list below). Arm: upper arm stock +140 mm (282.2 mm plate), forearm stock +150 mm (280.7 mm plate), from the 57 mm study (#31): every square at 15 degrees or less on 57 mm squares with a border up to 51 mm.

One page. Times and grams are OrcaSlicer estimates for the **Bambu X1C** (`slicer/projects_estimates.json`), **not measured**. Details: `PRINT_SETTINGS.md`, `SUPERNODE.md`, `VERIFY.md`, `docs/USER_CHECKLIST.md` (the one ordered list), `docs/ANTI_TIP.md`, and issue **#140** (prototype plan, expected failure points, stop rules).

## Before the day (do once)

- [ ] Supernode membership: enrol in the bCourses course (https://bcourses.berkeley.edu/enroll/CB6KLT), follow the lab-member steps, attend the **in-person safety training** and the **fabrication training** (3D printers).
- [ ] Email supernode@lists.berkeley.edu (draft in `SUPERNODE.md`): PLA filament available? booking? may a print run while you wait? Say it is several prints of 0.5-7.5 h each. (PLA needs no fume permission.)
- [ ] Copy this folder to a USB stick: at minimum `slicer/bambu_x1c_projects/PLA/`, `stl/`, `upstream/SO-ARM100/STL/Gauges/`, `PRINT_SETTINGS.md`. **Open every project in Bambu Studio on your laptop first** (they were only sliced by the command line; check the part sits on the plate and the modifier box is on the long span).
- [ ] Order the spring pack, the 12 V 5 A supply, cork-rubber mat and foam strip (list in `docs/USER_CHECKLIST.md` section 1) and **test the spring** (hang-weight test, `README.md` section 3) before the arm is finished.

## Bring

- [ ] **1 kg spool of PLA** (dry; PLA+ is what upstream tested). The prototype list below needs about 430 g (about 500 g with the fingertips); one spool is enough only if nothing fails, bring a second. Do not count on Supernode having filament.
- [ ] USB stick; a laptop with Bambu Studio or OrcaSlicer; your CalNet login and keycard.
- [ ] **One STS3215 servo** (for the fit gauge), flush cutters, hobby knife, pliers, 2.0 / 2.5 / 3.0 mm drill bits (or a pin vise), sandpaper, isopropyl wipes, calipers or ruler, a **kitchen scale to weigh every part**, a marker for the creep reference lines.
- [ ] A bag for parts (nothing may stay on tables overnight). Label parts as you go.

## Print order (X1C, PLA, one plate each; the long links are 281-282 mm and sit diagonally on the bed)

Projects: `slicer/bambu_x1c_projects/PLA/` (Bambu PLA Basic profile, textured PEI plate, per-region infill modifier on the long span, tree supports 45 degrees). This is the order of #140; a stop rule applies after every row.

| # | Plate | Est. time | Est. filament | What it tests | Check before the next part |
| --- | --- | --- | --- | --- | --- |
| 1 | `0_fit_gauges` | 23 m | 14 g | servo pocket fit | an STS3215 enters `Gauge_0` snug (firm hand pressure, no rattle); else XY hole compensation +-0.05..0.10 mm (`PRINT_SETTINGS.md`). The compensation was last tuned for ASA, so check PLA first |
| 2 | `1_forearm_plus150` (281 mm) | 4 h 38 m | 118 g | warp, adhesion, pocket accuracy | corner lift at the bed edges (only 12-17 mm to spare diagonally); pockets and horn holes off size. Weigh it |
| 3 | `1_upper_arm_plus140` (282 mm, spring ear) | 7 h 24 m | 174 g | sag, spring ear | sag: FE says about 1.4 mm plate-tip drop at 3 g, several mm = stop and report; layer splitting at the ear root; **creep** at the ear under the spring preload (24 h, reference line). Weigh it |
| 4 | `1_shoulder_bracket_springpost` | 3 h 08 m | 81 g | post strength, heat | **creep** at the post; **heat** (T7: pocket wall must stay below 45 C). Weigh it |
| 5 | `8_cclamp_shoes` (two shoes) | 39 m | 30 g | anti-tip hold-down | cracking under clamp force (PLA is brittle), base rocking or slipping: **highest safety risk, T11 is the gate** |
| 6 | `2_wrist_camera_mount` | 31 m | 14 g | fit, camera view | the camera on its side can hit the table at wrist rolls of about +0.5 to +2.7 rad when parked: keep the parked roll near 0 |
| 7 | slim fingertips (`9_fingertips_slim`: both jaws on one plate, 6 walls, 30% infill), optional for the prototype | 3 h 15 m | 72 g | fit, stiffness, clearance (#137) | thin tips flex under grip force; fit on the stock gripper; pad friction (T12) |

Prototype total, rows 1-6: 16 h 43 m and 431 g; with the fingertips (row 7) 19 h 58 m and 503 g. The 40% infill modifier over the long spans (stiffness) is part of rows 2 and 3; to skip it, delete the "span stiffness" modifier in Bambu Studio's object list (+8 g and +1-2 h each; sag +about 20%).

## Measurements to bring back (they feed #136, #61 and #137)

Sag (upper arm horizontal, unpowered then powered); heat (T7, stop at **45 C**); creep of the ear and the post after 24 h; spring rate; pad friction (T12) and joint back-drive (T13); the mass of every printed part. Details: **#140** and `docs/USER_CHECKLIST.md` section 4.

## Stop rules (safety first; from #140)

- Unpowered fit, sag and creep checks first.
- Powered tests only with: both C-clamps on (and T11 passed); slow speed and small motions; E-stop in reach and the area clear; never left unattended; teleop only via `teleop_long.py` (`--dry-run`, then `--check-only`, then live with `--i-am-at-the-robot`).
- **No fast or full-range motion and no games until #61 (anti-tip with margins, test T11) and T7 pass.**
- Stop immediately on any of: base rocking or lifting; whitening or cracks at the spring ear, the post or the clamp shoes; pocket temperature at or above 45 C; a servo slipping or clicking; sag of several mm.

## At the printer

1. Take the lid off or open the door (PLA). Clean the textured PEI plate (no touching the print surface); load the spool, set the filament type to PLA.
2. Load the 3MF in Bambu Studio on the Fabrication PC; confirm printer = X1C 0.4 nozzle, filament = PLA, supports on (tree, 45 degrees). The links sit diagonally on the bed: leave them as arranged. Slice, send.
3. Watch the first layers. Take a photo of the plate before you leave the room.
4. When done: let the plate cool, remove the parts, clean the plate, take everything with you, **weigh each part and write the mass on it**.

## If a print fails

- **Not sticking / corner lifting in the first minutes:** stop, wash the plate with dish soap, retry; add a 5 mm brim (long diagonal parts lift easily).
- **Spaghetti or part knocked off mid-print:** stop; reprint only that part.
- **Supports fused into the servo pocket or around the spring pin:** cut out with flush cutters, finish with a knife and a drill bit by hand. Do not force a servo in. Do not bend the pin: it holds the spring.
- **Fit gauge says tight/loose:** that is a setting change (hole compensation), not a failed print.
- **X1C busy or broken:** neither long plate fits the Prusa MK3S+; they need a bed of at least 256 mm (another X1C/P1S/similar) or a print service (https://github.com/TheRobotStudio/SO-ARM100/blob/main/3DPRINT.md); upload `stl/long_arm/*.stl` and `stl/springs/Rotation_Pitch_SO101_springpost.stl`.

## Decisions already made

1. **Size:** long arm, upper arm stock +140 mm and forearm stock +150 mm, one arm, no rail, no second station.
2. **The leader stays STOCK** (user, 2026-11-18): no long links, no spring, stock clamping; joint angles map 1:1 (`docs/LEADER_STOCK.md`).
3. **12 V servos, no servo purchase** (the follower's six servos are 12 V STS3215, 30 kg*cm); one 12 V, 5 A supply and the Waveshare adapter for the follower; the leader keeps its stock servos, board and 5 V supply (never put 12 V on its bus).
4. **Spring:** one, for the follower (`README.md` section 3); printed anchors included; must be **tested** before use.
5. **Base hold-down:** your two C-clamps on the base's rear side ears with the two printed shoes, a cork-rubber mat under the base, 80 kgf per clamp (`docs/ANTI_TIP.md`, `docs/USER_CHECKLIST.md`); PROVISIONAL until T11 and the margin analysis in #61 pass.
6. **Material:** PLA only on the Bambu X1C. The heat risk (servo cases reach 60-70 C near stall, PLA softens at 54-57 C) is handled by the T7 gate (pocket wall below 45 C), not by another plastic: if T7 fails, the arm does not run until the cause is fixed.

## UNUSED: the two-piece (spliced) links and the MK3S+ files

Not part of any list above. The files stay in the repo (`stl/split/`, `slicer/prusa_mk3s_projects/`, `README.md` "Two-piece links") in case the X1C becomes unavailable; their FE, splice hardware and re-torque steps were never finished (issue #67), and one-piece links are stiffer.
