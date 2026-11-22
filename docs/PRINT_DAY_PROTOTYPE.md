# PRINT DAY, Monday 2026-11-23: long-arm PROTOTYPE (Bambu X1C, PLA)

> **PROTOTYPE. NOT PRINT-READY. NOT VERIFIED.** You are printing a learning prototype on purpose (#140). Open problems are in #138 and listed at the bottom. Nothing printed from this sheet is "final". Times and grams are **slicer estimates, not measured**: Bambu Studio 2.09 CLI first (the printer's own slicer), Orca 2.5.1 CLI second (it is slower and more conservative) (no Bambu Studio GUI run, nothing printed yet).

> **A/A2 brim fix applied (2026-11-22):** the upper arm is nudged +4 mm in y; all four plates re-sliced with Orca AND with the real Bambu Studio 2.09 CLI: every move, brim and supports included, stays inside the bed (`tools/verify_packed_plates.py`). Still open the files in Bambu Studio and check before you slice.
>
> **#1 STRUCTURAL RISK TO WATCH: the upper-arm ear boss under the steel pin (FE SF 2.0 at the 27.5 N working peak, 1.5 at the 36.7 N hard stop, target 3).** Details and inspection criteria in section 5. Cheap print-time options if you want margin (design NOT changed; your call): more walls or 100% infill around the boss (delete the modifier or add one, 6 walls on the upper arm), and a larger washer under the bolt head and nut to spread the load.

## 1. Plates (files in `hardware/so101_extended_print/slicer/bambu_x1c_projects/PLA_packed/`)

Each long link needs the bed diagonal (about 247 of 256 mm), so 2 long plates is the minimum. All parts fit 256 x 256 with at least 8 mm between parts (checked by `tools/verify_packed_plates.py`, mesh by mesh against the current STLs: steel-pin holes in, no fingertips).

| Order | Plate (file) | Parts | Bambu Studio est. | Orca est. |
| --- | --- | --- | --- | --- |
| 1 | `G_gauges.3mf` | both fit gauges | 24 m, 14 g | 23 m, 14 g |
| 2 | `B_forearm.3mf` | forearm +150, shoulder bracket (steel-pin hole), 2 C-clamp shoes | 8 h 31 m, 255 g | 9 h 35 m, 261 g |
| 3 | `A2_upper_arm_no_gauges.3mf` | upper arm +140 (spring ear, steel-pin hole), wrist camera mount | 5 h 47 m, 189 g | 7 h 13 m, 193 g |
| total | SAFE (3 plates) | all 8 parts | **14 h 42 m, 457 g** | 17 h 11 m, 468 g |

**SAFE (above) is the recommendation:** the gauges are the only check of the XY hole compensation, which was tuned for ASA and is untested in PLA; a 0.1 mm error ruins a 7-9 h plate. **MIN (2 plates, no gauge pre-check):** `A_upper_arm.3mf` (upper arm + camera mount + both gauges, Bambu 6 h 10 m, 202 g; Orca 7 h 36 m, 207 g) and `B_forearm.3mf`. Bring a second spool: 1 kg covers the list only if nothing fails.
Order rationale: forearm plate first (warp at the bed edge, and it carries the bracket and the C-clamp shoes: the T11 safety gate and the steel-pin boss), then the upper arm (sag, spring ear).

## 2. X1C settings (already inside the 3MFs; confirm in Bambu Studio)

Printer X1 Carbon 0.4 nozzle, **Bambu PLA Basic**, textured PEI, door open / lid off. **0.20 mm layers**; walls 4 (upper arm and bracket 5; shoes 6 walls, 100% infill); 5 top / 3 bottom layers; **20% gyroid**, plus a 40% "span stiffness" modifier box on the long span of both links (delete it to save 8 g and 1-2 h; sag +20%); **tree(auto) supports, 45 degrees, everywhere**; auto brim 5 mm (the tree supports get a brim); no wipe tower, one filament, AMS not needed.
**Orientation: leave the links diagonal exactly as arranged** (the layer direction was chosen for the stress: do not rotate or lay them differently). After loading in Bambu Studio check that **nothing, brim and supports included, crosses the bed edge** (the first release did: brim at y = -1.8 mm on the upper-arm plate, fixed by a 4 mm nudge; the forearm plate's brim comes within about 2 mm of the right edge, x = 254). If Bambu Studio flags anything, move that part away from the edge, not the other parts.

**Look at the first layers:** the X1C start G-code draws a purge line along x = 10 mm (y 20 to 200); on B and A/A2 the supports of the bracket and the upper-arm tip sit right next to it. Toolpath pictures: `drawings/packing/*toolpath.png`.

## 3. After each plate

Let it cool, remove with a spatula, **weigh every part and write the mass on it**, photograph the plate. Cut supports out with flush cutters, then a knife: **servo pockets, horn holes and the two M5 pin holes** (supports fill the horizontal holes; the slicer does not block them). Pin holes: pass a 5.0 mm bit by hand, test an M5 screw, ream with 5.5 mm only if tight (do not enlarge more). Horn holes: 2.0 / 2.5 / 3.0 mm bits by hand. **No sanding of the servo pockets until the gauge result says so.** Do not file the bracket's strut. Take everything home; nothing stays on tables.

## 4. Hardware you must have (from `BOM.md`)

- **One STS3215 servo for the gauge test** and the six 12 V STS3215 for the arm (already owned); flush cutters, knife, pliers, drill bits **2.0 / 2.5 / 3.0 / 5.0 / 5.5 mm** and a pin vise, calipers, kitchen scale, marker (creep reference lines).
- **Steel spring pins (#136):** **ISO 7380 M5 button-head screws: 1 x M5 x 35 (shoulder-bracket anchor) and 1 x M5 x 20 (upper-arm anchor), stainless; 4 x M5 DIN 9021 washers (OD 15 x 1.2; NOT DIN 125); 2 x M5 thin nuts (DIN 439, 2.7 mm); medium thread locker.** Head on the OUTER side, nut inner (ASSEMBLY step 8). The hardware agent found the two screw listings by search only: check the packs say ISO 7380 / stainless; the washers, nuts and locker have no link (any hardware store).
- Extension spring: CREEYA 22-pack, **the 1.2 mm wire x 12 mm OD x 70 mm size** (Amazon B0D1N3DKYJ); a 7.0 mm drill bit must pass through both hooks; hang-weight test (T4) before hooking it.
- Wrist camera mount: 2 x M3 x 8 + 2 M3 hex nuts + 4 M2 screws (from the servo bags). **No heat-set inserts anywhere in this kit.** Longer 3-pin servo cables (+300 mm, elbow and wrist-flex).
- 12 V 5 A supply; **two C-clamps** (your own) with the printed shoes; cork-rubber mat, 1 mm EPDM strip, bathroom scale and luggage scale (T11).
- **Riser (not printed):** plywood/MDF block, 54.5 mm for 60 mm total height or about 34.5 mm for 40 mm total (#166). **Rule (ANTI_TIP.md, confirmed): 60 mm total needs each C-clamp to open at least 80 mm + t, the desk thickness (example: 40 mm desk, 120 mm opening); 40 mm total needs 60 + t (example: 100 mm).** Measure the clamp opening and t first; a clamp under 60 + t cannot hold either riser. Reach agent's clearance jobs (3764-3771) say: **NOT confirmed.** Reach (57 mm board, 60 mm riser) passes with margin 47-57 mm for the 95 mm-king sets, but the planner clearance check fails every knight square (64/64) for `uscf_regulation` (knight grasp 18 mm) and `wood_war_admiral_44` (grasp 6 mm; also at 40 mm), and 8 squares for `wood_classic_409`; `fide_c02` passes 384/384 at 5.5 and 60 mm. No no-riser run exists for the failing sets, so the cause (riser or the low knight grasp) is unknown. War Admiral margin is 16.7 mm at 40 mm (under the 20 mm wanted) and 26.7 at 60 mm. Use 60 mm only with a clamp opening that allows it; knights are the open item (#146).

## 5. What each part tests and where it is expected to fail (#140)

| Part | Tests | Expected failure points: look here first |
| --- | --- | --- |
| Gauges | servo pocket fit in PLA | too tight or loose: change XY hole compensation +-0.05 to 0.10 mm, reprint the gauge (not a failed print) |
| Forearm +150 (281 mm) | warp, adhesion, pocket accuracy | corner lift at the bed edges (12-17 mm spare diagonally); pockets/horn holes off size; supports fused in pockets |
| Shoulder bracket + spring post | steel-pin boss, heat | **boss cracks or crushes under the bolt/washer (pin NOT verified)**; creep at the post; heat: the shoulder holds torque and PLA softens at 54-60 C; heavy tree supports around the strut (clean carefully) |
| C-clamp shoes | base hold-down | cracking (PLA is brittle), whitening, base rocking or slipping. **Highest safety risk (#61)** |
| Upper arm +140 + spring ear | sag, ear, pin hole | sag (FE: about 1.4 mm plate-tip drop at 3 g; several mm = stop and report); layer splitting at the ear root; **ear boss under the steel pin**; creep over hours/days under the spring |
| Wrist camera mount | fit, view | camera hits the table at wrist roll +0.5 to +2.7 rad when parked: keep the parked roll near 0 |

**Steel-pin boss (open, #151/#138):** the hand calculation gives SF 4.3 (arm ear, parked, 23 C) down to 2.5 at 45 C, 2.6 at the working peak, against a target of 3; the FE does not resolve the 5.3 mm hole. **Local FE done (2026-11-22, `tools/boss_local_fe.py`; still NOT verified):** bracket boss SF 3.2 or more up to 40 N. **Upper-arm ear boss: SF 5.1 parked at 23 C, 2.9 at 45 C, but only 2.0 at the 27.5 N working peak and 1.5 at the 36.7 N hard stop (target 3; 1.4 / 1.1 if the bolt contact is a tight 60 deg arc).** Governing stress is across-layer tension and shear at the hole wall just inside the outer collar face (the hand calculation was optimistic). Not modelled: nut pretension, hole staircase, layer notches, 0.5 mm mesh. **Inspect the ear after the first powered hour and after T5:** whitening, a crack from the hole edge toward the rail, or an oval hole = FAIL, reprint with a thicker ear (or the layers parallel to the load). Pass: none of those, the hook position creeps under 1 mm. Do not drop the arm onto the spring-post stop before T5 passes.
**Anchor clearance (#151, #152):** the bracket's steel stack touches the upper-arm plates at shoulder_lift -60 deg and below (7 mm clear at -55, rerun with the shorter stack NOT done). **Powered limit: shoulder_lift >= -55 deg.** Hand check before ANY power: fold the elbow, lean the arm back by hand with no force to -55 deg, gap at the stack at least 2 mm, else file or print a relief and recheck.

## 5b. Wrist camera: the printed mount is NOT the camera the team uses

- The printed part (`2_wrist_camera_mount`, on plate A2) is the **official SO-101 hex-nut mount for a 32 x 32 mm UVC module** (InnoMaker U20CAM class; the sim's `wrist_hw.py` models exactly that, lens 26 mm in front of the board).
- The team's real wrist camera is a **"Global Shutter Camera" (USB 32e4:0234)**, calibrated at 1280 x 720, fx 493, about 105 deg HFOV (`calib/camera_intrinsics_wrist.json`). Jack did **not** use the hex-nut mount: it sits in a white housing on an L-bracket off the side of the jaw, between the fingertips (`ik_chess/real/wrist_housing.py`, branch `port-nov21-old`).
- **Does it fit the 32 x 32 mount? Almost certainly not (about 80% sure).** Evidence: Jack's measured housing outline is about **50 x 44 mm** (back plane, lens off-centre), larger than a 32 x 32 board, and his hand-eye puts the lens **52 mm and 14 deg away** from the official lens position. I found no board size or hole pattern for 32e4:0234 in the repo and did not look up vendor data; **measure the module's board with calipers before trusting any fit.**
- **Recommendation:** print the official mount anyway (it is on plate A2, 14 g) as the spare, and for the long arm use a real 32 x 32 UVC module (the README's InnoMaker U20CAM-1080P) on it, or, if you want the Global Shutter, move Jack's housing and bracket over (his rig is on a different arm: do not take it while the team still uses it).
- **Calibration belongs to the camera and its mounting.** `camera_intrinsics_wrist.json` is for the Global Shutter lens only: a different module needs new intrinsics (ChArUco). `calib/wrist_hand_eye.json` (camera centre about (3, 49, -68) mm in the gripper frame) is for Jack's bracket on the stock arm: **any move of the camera, to the hex-nut mount or to the long arm, means re-running the hand-eye calibration** (`handeye-capture`, `handeye-solve`). Until then the wrist camera is not usable for grasp refinement on the long arm.

## 6. Open problems (#138), none closed

1. Steel pin boss not verified (T5, hand check, local FE). 2. Spring rate unmeasured (T4). 3. **Anti-tip not verified:** T11 needs at least 86 kgf per clamp (91 at 40 mm, 93 at 60 mm riser) for the blocked-TCP stall; at 80 kgf the safety factor is 1.39 against 1.5, only the TCP <= 250 mm rule protects it. 4. **PLA heat (T7):** stop at 45 C, steady at or below 38 C. 5. **Elbow (and borderline shoulder) torque margin** does not fit LeRobot's 6 deg lead cap at P 16: fix is the servo-settings test below, not yet run. 6. Latched overload protection (#141). 7. Long-arm size vs real piece sets (#146): placement margin and the riser decision above. 8. Real board not confirmed (#5); #71 follow-ups (backlash, spline slip, base FE). 9. Nothing printed, weighed or opened in the Bambu Studio GUI.

## 7. After assembly (stop rules: both clamps on, slow, small motions, E-stop in reach, never unattended; teleop only through `teleop_long.py`: `--dry-run`, `--check-only`, then live `--i-am-at-the-robot`; never connect while the arm holds a pose)

- [ ] **T11 clamp pull test (#61, gate before any fast or full-range motion).** Each clamp reads at least **86 kgf** on the bathroom scale (91 / 93 with the 40 / 60 mm riser; 34-85 kgf = LIMITED pass, TCP <= 250 mm rule mandatory; under 34 kgf FAIL, use toe clamps). Torch on shoes and ear: no whitening or cracks. Pull UP 20 kgf at the base rear edge and at one rear corner, 10 min: lift under 0.3 mm, creep under 0.1 mm. Slide 5 kgf: under 0.5 mm. Rock by hand: none. Repeat the lift with the pan servo powered. Post numbers on #61.
- [ ] **Elbow servo-settings test (#141, `docs/LON207RM_JOINT_MARGINS.md`).** Record the current registers first. Joint by joint, at most 3 deg/s: P 16 baseline, then **P 24, then P 32 with D raised in step (D 48 / 64), lead cap kept at 6 deg**. PASS: holds the target within 6 deg in every board pose; peak-to-peak at standstill under 0.3 deg over 10 s, no buzz, current ripple under 15%, temperature rise under 10 C in a 2 min hold; peak Present_Load on a 6 deg step under 70% (latch at 80%). Any oscillation or buzz or overload flag: back to the previous P, stop.
- [ ] T7 temperature: pocket wall under 45 C always, steady value at or below 38 C. T5: spring at the 173 mm hard-stop length for 24 h, no crack, pin distance change under 0.5 mm.
