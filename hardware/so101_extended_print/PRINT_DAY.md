**One-page sheet for Monday: `docs/PRINT_DAY_PROTOTYPE.md`** (plates, settings, hardware, test points, open problems). Check the plates with `tools/verify_packed_plates.py`.

# Print day checklist (Supernode, 246 Cory Hall): PROTOTYPE print, PLA, Bambu X1 Carbon

> **NOT READY TO PRINT THE FINAL KIT (2026-11-21).** Open problems are tracked in **#138**: the PLA recompute (#136: masses, FE, creep, heat, spring), anti-tip with margins and the real hold-down test (#61, T11), the measured spring rate, the real board's dimensions (#5), the structural follow-ups (#71) and the long arm's elbow margin (#141).
> **What IS allowed: the PROTOTYPE print of #140**, a learning print whose job is to find the expected failure points on real hardware early. Nothing printed from this page is "final".
>
> **Decisions (user, 2026-11-20): printer = Bambu Lab X1 Carbon, material = PLA only** (ASA is dropped; the ASA study in `MATERIALS.md` is history). **Follower only** (the leader stays stock, `docs/LEADER_STOCK.md`). **One-piece links on the X1C are the default**; the two-piece (spliced) links, the MK3S+ files and the splice hardware are **UNUSED** (kept in the repo, not on any list below). Arm: upper arm stock +140 mm (282.2 mm plate), forearm stock +150 mm (280.7 mm plate), from the 57 mm study (#31): every square at 15 degrees or less on 57 mm squares with a border up to 51 mm.

One page. Times and grams are OrcaSlicer estimates for the **Bambu X1C** (`slicer/projects_estimates.json`), **not measured**. Details: `PRINT_SETTINGS.md`, `SUPERNODE.md`, `VERIFY.md`, `docs/USER_CHECKLIST.md` (the one ordered list), `docs/ANTI_TIP.md`, and issue **#140** (prototype plan, expected failure points, stop rules).

## Before the day (do once)

- [ ] Supernode membership: enrol in the bCourses course (https://bcourses.berkeley.edu/enroll/CB6KLT), follow the lab-member steps, attend the **in-person safety training** and the **fabrication training** (3D printers).
- [ ] Email supernode@lists.berkeley.edu (draft in `SUPERNODE.md`): PLA filament available? booking? may a print run while you wait? Say it is several prints of 0.5-7.5 h each. (PLA needs no fume permission.)
- [ ] Copy this folder to a USB stick: at minimum `slicer/bambu_x1c_projects/PLA_packed/`, `stl/`, `upstream/SO-ARM100/STL/Gauges/`, `PRINT_SETTINGS.md`. **Open every project in Bambu Studio on your laptop first** (they were only sliced by the command line; check the part sits on the plate and the modifier box is on the long span).
- [ ] Order the spring pack, the 12 V 5 A supply, cork-rubber mat and foam strip (list in `docs/USER_CHECKLIST.md` section 1) and **test the spring** (hang-weight test, `README.md` section 3) before the arm is finished.

## Bring

- [ ] **1 kg spool of PLA** (dry; PLA+ is what upstream tested). The packed plates need 468 g (about 480 g with the steel-pin changes); one spool is enough only if nothing fails, bring a second. Do not count on Supernode having filament.
- [ ] USB stick; a laptop with Bambu Studio or OrcaSlicer; your CalNet login and keycard.
- [ ] **Spring pin hardware (steel, #136): ISO 7380 M5 button-head screws M5 x 40 (shoulder bracket) and M5 x 20 (upper arm), 4 x M5 DIN 9021 washers (OD 15), 2 x M5 thin nuts (DIN 439), thread locker**, a 5.0 and a 5.5 mm drill bit; head on the OUTER side, nut inner (ASSEMBLY step 8); hand check at -55 deg.
- [ ] **One STS3215 servo** (for the fit gauge), flush cutters, hobby knife, pliers, 2.0 / 2.5 / 3.0 mm drill bits (or a pin vise), sandpaper, isopropyl wipes, calipers or ruler, a **kitchen scale to weigh every part**, a marker for the creep reference lines.
- [ ] A bag for parts (nothing may stay on tables overnight). Label parts as you go.

## Print order: PACKED plates (X1C, PLA; the user's ask: the fewest files, the most parts per bed)

Projects: `slicer/bambu_x1c_projects/PLA_packed/` (built by `tools/build_packed_3mfs.py` from the packing of `tools/pack_plates.py`: parts placed by their top-view hulls, bed margin 3 mm, 8 mm between parts, the X1C's 18 x 28 mm front-left exclusion respected; per-object settings and the infill modifier on the long spans are inside the 3MF; sliced with the Orca command line, **never opened in the Bambu Studio GUI: open each one first and check every part sits on the plate**). Top-view figures: `drawings/packing/`. Each long link needs the bed diagonal (about 247 mm of the 256), so two long links can never share a plate: **2 plates is the minimum**.

**Times below are Orca's; the Bambu Studio 2.09 CLI slice of the same files (the printer's own slicer, `slicer/packing/bambu_estimates.json`) is shorter: MIN 14 h 41 m, 457 g; SAFE 14 h 42 m, 457 g. The upper-arm plates were nudged +4 mm in y (brim was off the bed); `tools/verify_packed_plates.py` checks the G-code of both slicers stays inside the bed.**

**Option MIN (2 plates, 17 h 10 m, 468 g):**

| plate | file | parts | Est. time | Est. filament | What it tests / check |
| --- | --- | --- | --- | --- | --- |
| 1 | `A_upper_arm.3mf` | upper arm (+140, spring ear, steel-pin hole) + wrist camera mount (optional spare; Jack's camera and bracket are reused) + both fit gauges | 7 h 36 m | 207 g | fit gauges first thing when it finishes (STS3215 snug in `Gauge_0`); sag, ear, hole size; camera view |
| 2 | `B_forearm.3mf` | forearm (+150) + shoulder bracket (steel-pin hole) + both C-clamp shoes | 9 h 35 m | 261 g | warp at the bed edges, pockets, bracket post, shoes (T11 is the gate) |

**Option SAFE (3 plates, 17 h 31 m, 468 g): a separate 23-minute gauge plate first.** `G_gauges.3mf` (both gauges, 23 m, 14 g), then `B_forearm.3mf` (forearm first, as in #140: it carries the bracket and the C-clamp shoes), then `A2_upper_arm_no_gauges.3mf` (upper arm + optional spare camera mount, 7 h 13 m, 193 g). **Recommended:** the gauges are the only check of the XY hole compensation (all project files set it to 0 in PLA and in the earlier ASA files; no tuned value is recorded, see `docs/PRINT_DAY_PROTOTYPE.md` section 1); a 0.1 mm error in the servo pockets ruins a 7-9 hour plate, and the gauge plate costs 23 minutes and one more bed change. Print the gauges, test an STS3215 in both, adjust the XY hole compensation if needed (`PRINT_SETTINGS.md`), only then start the long plates. MIN is right only if you cannot get a second printer session.

Stop rule after every plate: weigh each part and write the mass on it; check corner lift at the bed edges (the long links have only a few mm to the bed edge); check the steel-pin holes with a 5 mm drill or the M5 bolt (ream with 5.5 mm if tight).
Single-part projects in `slicer/bambu_x1c_projects/PLA/` are the older one-part-per-plate files (upper arm, forearm, bracket, camera mount, gauges, shoes): use them only to reprint ONE part after a failure.
The 40% infill modifier over the long spans is part of both long-link objects; to skip it, delete the "span stiffness" modifier in the object list (+8 g and +1-2 h each; sag +about 20%). The slim fingertips are NOT printed (user, 2026-11-21: the stock gripper stays, #137 closed).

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
