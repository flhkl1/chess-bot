# Long arm on the real rig: what is known, by how well it is known (DRAFT, 2026-12-05 night)

Purpose: a clean start. Every line says where its evidence is. A line moves up a bucket only when the evidence for that bucket exists
(a run id AND a measured number for VERIFIED). Drafted by simfix (Andrew's side) from `docs/DEC3.md` (evening 12-03, night 12-03/04, 12-05),
the `git log` of this branch and Jack's agent's status on #439 (comment 7451243687, 12-05 evening). It is a proposal for Jack's branch:
edit freely, and downgrade anything that does not hold. Nothing here was measured by the author.

Rig: Jack's stock follower converted to the long links (+140/+150 mm), 70 mm shoulder spring, base on the table, 27.25 mm folding board
rank 8 ~263 mm out, C920 overhead + Sonix side + global-shutter wrist camera. Config `calib/ik_real_long.json`.

## 1. VERIFIED on the real arm (run id AND a measured number)

| What | Run / artefact | Number |
|---|---|---|
| Wrist-board check corrects the board model | runs 203735, 204318 (`run.py wrist-board`, six hovers) | correction (-4.3, -9.6 mm, -0.1 deg); afterwards every square reads within ~5 mm (DEC3 evening) |
| Fixed cameras re-posed by PnP on the board's inner corners | `scripts/long_arm/pose_fixed_cams.py`, `calib/extrinsics_long.json` (no run id: a calibration artefact) | side 1.11 px over 49 corners (colours 36/36); overhead 0.88 px over 32 corners |
| Long-arm kinematics fitted to a wrist-camera lattice sweep + the teleop touches | commit 16099204, `runs/20261203_231154/fit_kinematics.json` | commit body: "reprojection 10.7 -> 2.6 px rms (held-out looks 11.0 -> 2.7), touches median ~12 -> ~5 mm (their own noise ~4-8 mm)". The touch figure is therefore at the touches' own noise floor |
| Touch-off probe: the real jaws end higher than the model | `run.py probe`, spots b6, g5, e6, d4 (night 12-03/04; run id not stated in DEC3) | jaw met the board at TCP +1.75 mm (-0.4 .. +4.1) over the board model; the model's fingertips are 6.3 mm below its TCP, so the real jaws end ~4.5 mm higher (`setup.jaw_shift` 0.0045) |
| The real gripper holds a queen at another angle than the twin | run 215327 | real +6.7 deg vs twin -5.2 deg (+11.9 deg); gripped 3.7 mm above the plan |
| Exposure re-lock | 12-05 (no run id) | overhead gain 127 -> 55; every square the arm did not hide then read correctly |
| P 16 cannot hold the long forearm out | run 200940 | elbow stuck at +5.3 deg (asked -5.5) at ~29 % load; LeRobot's 6 deg goal cap = ~31.6 % torque at P16, the elbow needs ~36.6 % |
| Servo tracking at P32/D64 (lift, elbow; flex P16) | runs 203735, 204318, 211754, 212926, release `data-20261203`; replay by simfix, #478 | rms of command - measured: pan 0.6-0.7, lift 0.8-0.9, elbow 1.4-1.5, wrist flex 1.3-1.7, roll 0.5-1.0 deg; tip error mean 6.3-6.5 mm, p95 13-15 mm, max 20-35 mm |
| Table is level in the arm frame, the board tilts 1.4 deg | night 12-03/04 touch-off at (-287, 389) mm: no contact down to TCP 4.5 mm (twin had the table at 8.2 mm) | left-side grasps were 6 mm high (run id not stated) |

## 2. REPORTED by Jack's agent, logs not uploaded (cannot be checked until the runs are in git or a release)

| Claim | Runs named | Source |
|---|---|---|
| Wrist aim: PiecePose at the hover, the move re-planned from there. Black pawn hops d4-e4-e5-d5: 8 of 8 moves done, 6 first try | 161822, 162041 (12-05) | #439 comment 7451243687, commits e0ec5525, 079a21c5 |
| The look's bias, calibrated on a pawn set between the open jaws: +6.3 mm along the closing axis, +12.5 mm across, same from 65 to 110 mm camera height | `scripts/long_arm/look_calib.py` | #439 comment |
| Overhead PiecePose read all 32 pieces of the start position correctly (the YOLO reader read one pawn as two, ghosts after moves) | not named | #439 comment, merged #479 |
| 5.7 s of motion for one move (was 7.5-8.9 s) after the dead-time cuts | one move, not named | #439 comment, commit 73fdf3cc |
| Landing error landed - commanded on 15 squares of ranks 4-6: +0.3..+5.5 mm in x, -8.6..-12.5 mm in y, very steady | runs 162541, 163119, 163533 (`tour_place` events) | #439 comment; `calib/landing_long.json` is PARTIAL and is not on this branch yet |
| The replayer burst after the 0.4 s grasp check (wrist flex 220 deg/s, lag 4-7 deg, stall guard stopped it 42 mm off) is fixed | run 161544 (failure), fix 06a17507 | #439 comment; test added |

## 3. FAILED: what did not work, with the evidence

- **YOLO piece detector: 0 boxes** on overhead, side and wrist views of 32 pieces in the evening light (DEC3 evening, 12-03; no run id).
- **Two of three "holding" verdicts were false.** The jaw angle alone cannot tell friction, a neighbour's head or the piece.
  - 211754: nothing picked, the log said OK (the jaw stopped at the hover at 8.1 deg was taken for contact).
  - 212926: the jaw closed on a neighbour's head (a white pawn 8 mm closer than the hand-marked position) at 2.7 deg.
  - 215327: the queen was gripped 3.7 mm high and slipped out in the lift.
- **Places stood 4-6 mm above their plan** (runs 220351, 222217, 225338); the f1 bishop landed half a square off, on the f2/f3 line. The sag feed-forward refit on sent - measured explains almost nothing (R2 0.03).
- **The push grasp tipped three tall white pieces** (commit 25fdd72e; the three runs are not named).
- **The wrist locators cannot segment a piece on the checkerboard** (night 12-03/04): background subtraction, two-view warp, colour mode (worked on one look of three). The black-piece locator took the arm's shadow, then the black tape, for a pawn (run 013555). The moving jaw pushed a target into a neighbouring piece (runs 015047, 022306). A pawn held ~22 mm up a 28 mm pawn fell out in the carry (run 014118).
- **Two runs opened the servo port at once and both died** (run 014453); fixed by a lock (see section 4).
- **First 12-05 tour:** the pick at e5 missed by more than the jaw opening, and every plan ran at x0.25 because of the joint caps (commit eaac6759; no run id in the commit).
- **Self-play stuck at 1.d4** (#439 comment, runs not named). Game 1: a blind grasp at d2 (ranks 1-3 have no landing data) knocked over the white side. Game 4: three matched neighbours put d2 11.5 mm off, the grasp missed, the retry was blocked on the way down (tracking error 25.6 deg for 0.6 s, "probably a servo dropping out").
- **Still open per #439:** 3-4 plies per game find no collision-free grasp (gripper body hits a neighbour by 1-11 mm: Bg7-f6, Rf8-e8); 6-8 plies per game plan at 9-15 s; picks at b4, c5, d5 miss now and then; the far ranks have no landing data.
- **The absolute +-95 deg roll window left b8 and f8 of the start position with no grasp** (their roomiest grasp needs +125..+150 deg). Found by the twin's planner, not by an arm run; the real limit is the camera cable (180 deg per plan).

## 4. CHANGED on the real arm, outcome not recorded

Each of these was changed after a failure above; DEC3 and the log do not say whether the next run improved. Do not read "changed" as "fixed".

| Change | Commit |
|---|---|
| Grasp check only in the grasp's descent/close phases; sustained jaw stall instead of a 2-tick rule; stall judged at the jaw's tightest point; a "contact" far wider than the planned hold is a lagging jaw (4 deg bound) | 86c46067, 1f9dae94, bae29c5a, 5310bdf0, 878f4d43, 7711cf07 |
| Release opens past the REAL contact | 7a4570b1 |
| Droop trim finishes the grasp (long arm stood 5-9 mm short at table grasps); place trim (6 mm downward cap, load guard) | e40d44bf, 3354259f |
| Servo temperature in the telemetry, between-moves stop at 45 C | cf5f312f |
| One real-arm run at a time (lock in `ik.sh`) | b930b4b1 |
| Twin's jaws and TCP 4.5 mm up the gripper axis (`jaw_shift`), table level in the arm frame | d9cd0c1f, 476abc45 |
| `gripper_offset_deg` 3.85 (the real jaw reads more open than the model) | 401da2eb |
| P32/D64 on lift, elbow, wrist flex at every connect; speed caps 60/50/50/60/86 deg/s (12-05) | 8b1ee657, de53e720 |
| Pre-close look across the jaws; push grasp onto the fixed pad with a 9 mm stand-off | b5728abe, 22a34f38, d15c4462 |
| Wrist aim from the hover; the replayer clock resyncs after the grasp check | e0ec5525, 06a17507 |
| Pre-release hold 0.6 s, grasp check 0.25 s, gentle close 0.5 rad/s | 73fdf3cc |

## 5. SIM / TWIN only (nothing on the arm)

- Dry run, game 0 with the robot as Black through the match loop: 39 of 39 moves planned, none over the 10 s cap; plan median 0.41 s (max 2.0), plan + motion median 5.9 s, max 9.7 s (DEC3 12-05).
- The parking pose hid 41 of the 64 squares from the overhead camera; the ready pose with roll 0 hides none (twin, 25 mm margin).
- The grasp IK of every square/type/heading/tilt is cached: 221 184 entries, ~8 min on 11 processes (`scripts/long_arm/fast_warm.py`).
- Reach: with the shoulder >= -17 deg, 40 squares out at the 92 mm hover at the old placement; at 263 mm everything is reachable at grasp height (DEC3 reach section, twin).
- The team's earlier model predicted ~7 deg elbow lag at the worst board poses; the real arm showed 2-6 deg at P16.
- Dry runs do not apply the servo range (the 85 deg parking elbow was beyond the calibrated 78.2 deg): only the arm shows it (run 200112).

## 6. What is NOT known (open, no evidence either way)

- Whether anything in section 4 improved the next run.
- Landing error on ranks 1-3 and 7-8; the far ranks' wrist looks.
- Whether the wrist-aim success (8 of 8) holds in a crowded position (the log says it registers on neighbours there).
- Whether the touch error after the fit is below its own noise (~4-8 mm): the ~5 mm figure is inside that noise.
