# Print day checklist (Supernode, 246 Cory Hall)

> # ON HOLD: do not print the arm links yet
>
> The user's requirement is that **every board square is reachable at 15 degrees tilt or less** ("all green" on the #31 heat map), for boards with squares **up to 57 mm**. The Extended links (+50 mm) are all-green only up to about **40 mm** squares, so the links in this kit are probably **not the final size**.
> The 57 mm study (#31, PR #44) will pick one of: longer links (about +60 mm beyond Extended per link), a rail along the board's depth, or two arms/stations. Until it decides, **only the small fit-test gauges (`0_fit_gauges`, 23 min) are safe to print.** Do not print `1a_follower_links`, `1b_leader_links`, or any other arm part.
> When the size is chosen, the link STLs get replaced at the exact chosen length for both follower and leader (`tools/lengthen_link.py` prepares that, see `LENGTHENING.md`); the slicer plates and times are regenerated then. The rest of the kit (settings, Supernode, BOM, assembly, leader) stays valid.

One page. Times are OrcaSlicer estimates for the **Bambu X1C** (not measured). Details: `PRINT_SETTINGS.md`, `SUPERNODE.md`, `LEADER.md`.
**Both arms get extended links (the extended leader is required)**, so there are two print sessions.

## Before the day (do once)

- [ ] Supernode membership: enrol in the bCourses course (https://bcourses.berkeley.edu/enroll/CB6KLT), follow the lab-member steps, attend the **in-person safety training**, and the **fabrication training** (3D printers).
- [ ] Email supernode@lists.berkeley.edu (draft in `SUPERNODE.md`): filament available? booking? may a print run while you wait? Say it is two ~5.5 h prints.
- [ ] Copy this folder to a USB stick: at minimum `stl/new_extended/`, `stl/optional/wrist_hexnut_camera_mount.stl`, `upstream/SO-ARM100/STL/Gauges/`, `slicer/bambu_x1c/`, `slicer/prusa_mk3s/`, `PRINT_SETTINGS.md`.
- [ ] Decide the open questions (below) so you do not decide at the printer.

## Bring

- [ ] **1 kg spool of PLA** (dry; PLA+ is what upstream tested). Both sessions need ~340 g in total, so one spool is enough. Do not count on Supernode having filament.
- [ ] USB stick with the files above; a laptop with OrcaSlicer or Bambu Studio (free) as backup; your CalNet login and keycard.
- [ ] **One STS3215 servo** (for the fit gauge) and, ideally, the old arms' servos and screws.
- [ ] Flush cutters, hobby knife, small pliers, 2.0 / 2.5 / 3.0 mm drill bits (or a pin vise), sandpaper, isopropyl wipes.
- [ ] A bag for parts (nothing may stay on tables overnight).

## Print order (X1C, one plate each)

| Session | # | Plate (3MF) | Time | Filament | Check before moving on |
| --- | --- | --- | --- | --- | --- |
| 1 | 1 | `0_fit_gauges` | 23 m | 14 g | the servo fits `Gauge_0` snug (firm hand pressure, no rattle). If not, change hole compensation (`PRINT_SETTINGS.md`) and reprint. Do not continue until it fits. |
| 1 | 2 | `1a_follower_links` (upper arm + forearm) | **5 h 31 m** | 155 g | stay for the first layers (~10 min): corners down, no stringing. |
| 1 | 3 | `2_wrist_camera_mount` (default print: our wrist-camera code #30 assumes it) | 31 m | 14 g | |
| 2 | 4 | `1b_leader_links` (the same two links, for the **leader**) | **5 h 31 m** | 155 g | same checks. Same settings as plate 2: no new gauge needed. |

Session 1 is about 6 h 25 m (169 g + 14 g); session 2 is 5 h 31 m (155 g); both together about 11 h 56 m and 338 g. The two link plates cannot be merged: four links do not fit on a 256 mm bed.
If you want less risk of losing a whole plate to one failure, print each pair as **two jobs**: upper arm 2 h 56 m, forearm 2 h 35 m. The leader-only parts (handle, trigger, wrist roll) are reused from the existing leader; do not print them unless one is broken (3 h 08 m, 80 g for all three).

## At the printer

1. Open the door / take the lid off (PLA). Textured PEI plate clean (no touching the print surface); load the spool, set the filament type to PLA.
2. Load the 3MF in OrcaSlicer/Bambu Studio on the Fabrication PC; confirm printer = X1C 0.4 nozzle, filament = PLA, supports on (tree, 45 degrees), 4 walls, 20% gyroid. Slice, send.
3. Watch the first layers. Take a photo of the plate before you leave the room.
4. When done: let the plate cool, remove the parts, clean the plate, put the filament back, take everything with you. Label the parts "F" and "L" (follower, leader) so the pairs do not get mixed.

## If a print fails

- **Not sticking / corner lifting in the first minutes:** stop, wash the plate with dish soap, retry; add a 5 mm brim.
- **Spaghetti or part knocked off mid-print:** stop; one link = 2.5-3 h, so reprint only that link. Do not restart a 5 h job you cannot finish before you must leave.
- **Supports fused into the servo pocket:** cut out with flush cutters, finish with a knife and a drill bit by hand. Do not force a servo in.
- **Fit gauge says tight/loose:** that is a setting change (hole compensation), not a failed print; reprint the gauge first.
- **X1C busy or broken:** use the Prusa MK3S+ with `slicer/prusa_mk3s/` (one link per session, ~7 h each, so four sessions for both arms).
- **Supernode cannot print it at all:** upstream lists printing services (Craftcloud, PCBWay): https://github.com/TheRobotStudio/SO-ARM100/blob/main/3DPRINT.md ; upload `stl/new_extended/*.stl` (order 2 of each).

## Decisions

1. **Arm choice (#31): decided, Extended.** The 6-DoF files stay in `upstream/` only.
2. **Extended leader: decided, REQUIRED** (user, 2026-11-18). Details and droop risk in `LEADER.md`.
3. **12 V servos: answered, no servo purchase.** **Assumption (user, 2026-11-17): "I have all 12V servos for everything", read as the leader too, so all 12 servos are 12 V STS3215, 30 kg*cm, magnetic encoder, metal gear. If that is wrong for the leader, say so; the 7.4 V fallback is noted in `LEADER.md`.** Both buses run at 12 V: each arm needs its own **12 V, 5 A or higher supply**; the Waveshare adapter (9-12.6 V) works for both. See `BOM.md` ("12 V buses").
4. **Wrist camera mount:** default print (31 min); our wrist-camera code (#30) assumes the hex-nut mount.
5. **Overhead mount parts:** not needed (the user keeps the existing overhead camera and adds the existing diagonal camera); STLs are in `stl/optional/` as an appendix only.
6. **Material:** PLA by default. Say so if you would rather have PETG (tougher, less stiff).
7. **Open (57 mm squares study, #31 agent):** if it recommends something other than the current links (longer links, a linear rail, an extra joint), this kit gets extended for both arms; do not print until it lands.
