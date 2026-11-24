# 2026-11-21: IK-only chess on the STOCK SO-101 with a small folding board

Branch `nov21`, started from `origin/ik-real` (d4da652d). This file is the running record of what changed and what we
learned; it is updated as the work goes on. Jack's lab notebook (`docs/LOG.md` on branch `jack/home-rig`) has the
minute-by-minute version.

**Where the code is (all on origin, 2026-11-22).** `nov21`: this branch, merged with the newer simulator.
`nov21-old`: the pre-merge code that `run.py --old` runs, with the game player (`play`) and the wrist-housing fixes.
`act-grasp-nov21`: `nov21` + the ACT grasp-collection tools. `jack/home-rig`: the motor-bus tools, the home rig's
camera intrinsics and the lab notebook.

**Update 2026-11-23: everything is in `main` now, and the old branches are deleted from origin.** `nov21`'s last commit
(58ed89ab, this note) was merged into `main`. `jack/home-rig` (merged via #181), `nov21` and `nov21-old` were deleted
after confirming their commits are in `main`'s history. To restore one locally: `git branch nov21-old 52056ec6`
(needed for `run.py --old`, which checks it out as `../chess-bot-ik-old`), `git branch nov21 58ed89ab`.
`act-grasp-nov21` (#163) is unchanged.

**Rig (not the one main's docs assume).** Stock SO-101 follower (LeRobot id `New`, 12 V STS3215) + stock leader,
a small folding magnetic board with a hinge between ranks 4 and 5, the arm standing on a ~43 mm book beside the board.
Cameras: Logitech C920 (overhead), Sonix USB2.0_CAM1 (side, mounted rotated 90 deg, used as the runner's `diagonal`
camera), global-shutter wrist camera. No long arm: main's long-arm (+140/+150 mm) choices do not apply.

**Goal.** Play chess with the IK-only runner (`ik_chess/real/run.py`), with the board and pieces measured from the
cameras, not assumed.

---

## Status

| Step | State |
|---|---|
| Lens calibration, all three cameras | done |
| Cameras <-> arm (ChArUco + jaw-tip touches + joint offsets) | done, ~4-5 mm |
| Board model from two views (square, hinge gap, height, tilt) | done |
| Piece set measured from the cameras | done |
| Dry-run plans (rung 0) | every move type except promotion |
| Parking pose = the arm's own upright rest | done |
| First powered run (hover over d4, e4, d5, e5) | FAILED: the elbow stalls leaving the parking pose (see Elbow) |
| Elbow load test, slow (5 deg/s) | PASS out to the ready pose and back (`runs/test_20261121_131921/`): elbow <= 4 deg behind, load <= 19.6 %, 33 C, no errors |
| Elbow speed sweep | 2.8 to 23.0 deg/s all PASS (lag 4.0 -> 5.5 deg): speed is not the cause (`scripts/nov21/lag_vs_speed.py`) |
| Hover test (92 mm), second attempt | PASS (`runs/20261121_134027/`): leave parking, hover d4 e4 d5 e5, back to parking; elbow lag <= 4.3 deg (failed run: 21.4) |
| Low hover (TCP 35 mm) | PASS twice (`runs/20261121_135134`, `_135316`): servo tracking at the holds <= 3.1 mm sideways, <= 2.3 mm toward/away, 1.2-3.1 mm low; runs agree to ~1 mm |
| First pick (e7e5, pawn + two kings) | next: `planner_margin_deg` 2.5 (wrist kept <= 94 deg), clock off |
| Camera colour: white balance + brightness | done (`white_balance.py`, `calib/camera_color.json`) |
| Find a piece with YOLO + both cameras | done: white queen on d5, 1.0 / 1.3 mm off centre (`yolo_pieces.py`) |
| Reach map (queen from d5) | rank 1 unreachable (372-388 mm from the base); rank 2 except c2, d2; b6 fails in the twin |
| Relocate the found piece (`run.py relocate --to a2`) | real run 14:18 (`runs/20261121_141803/`): MISSED the queen, aborted safely (see "First real grasp") |
| Wrist-camera grasp refinement | code exists (`refine.py`, `Session.wrist_offsets`), OFF: no hand-eye calibration for this rig yet |
| Wrist hand-eye calibration | hand-held capture too noisy (2 deg/view); self-driven capture 1 (24 views) solved: joint corrections + a 21 mm / 3.5 deg camera-registration error; capture 2 next |
| Calibration applied | joint corrections + camera/board correction + wrist mount (`apply_handeye.py`, 15:01) |
| Hover check d5 a1 a8 h8 g2 at 30 mm (`runs/20261121_150703/`) | PASS by eye; wrist frames: the model's squares sit on the real ones at every stop |
| Droop at full reach | a1 / g2 TCP 13 mm low and short (elbow / lift settle 2.3-2.4 deg short, P=16): replayer hold correction |
| Full speed (x1) | first ever x1 run aborted at leave home: wrist flex asked for 92 deg/s, overload unloaded it; `max_speed_rad_s` 0.8 for this arm |

---

## What changed in the code

| File | Change | Why |
|---|---|---|
| `src/robot/joint_bridge.py`, `ik_chess/real/driver.py`, `ik_chess/real/config.py` | `gripper_map: "percent"` (closed->closed, open->open) next to the default raw-tick passthrough | our gripper was homed ~758 ticks away from Kripner's: raw passthrough made "closed" = 52 % open |
| `ik_chess/real/driver.py` `Units.joint_limits_rad` | LeRobot-range limits now go through `from_lerobot` | the joint offsets (`joint_residual_deg`) shifted readings but not limits: a joint on its stop looked out of range |
| `ik_chess/real/safety.py` `validate_trajectory` | a trajectory may START outside the joint limits / TCP box if it only moves back toward them (joints monotonic; TCP never > 5 mm further out) and ENDS inside | the arm rests on its stops, beyond the sim model's joint ranges; the old check refused to move it at all |
| `ik_chess/ik_chess/geometry.py` `Layout` | `hinge_gap` (folding board: ranks 5-8 shifted by the gap), `arm_raise` (arm base height above the table; was a fixed 5.5 mm), `register_piece_profiles` | small folding board; arm on a book (board top 21 mm BELOW the arm base); camera-measured pieces |
| `ik_chess/ik_chess/scene.py` | robot frame placed at `L.arm_raise` | same |
| `ik_chess/real/boardlayout.py` | setup keys `hinge_gap`, `arm_raise`, `piece_profiles` | same |
| `ik_chess/real/config.py`, `ik_chess/real/twin.py` | `home_q_deg`: the parking pose (every run starts/ends there) is configurable; Twin sets `arm.HOME_Q` in place | the sideways-rotated HOME_Q only existed to keep the LONG arm out of the overhead camera |
| `ik_chess/real/tests/test_safety_replay.py` | tests for the start-outside rules | |

New tools (all in `ik_chess/real/`, run from the repo root with the env prelude below):

| Tool | What it does |
|---|---|
| `touch_live.py` | free-drive touch logger: live tip position, typed corner labels, logs joint angles too |
| `fit_touch_offsets.py` | fits the ChArUco sheet pose AND joint offsets (lift, elbow, wrist flex, tool length) to the touches, with flat-sheet / vertical-jaw priors, leave-one-out errors |
| `measure_pieces.py` | piece heights + radius profile from the two fixed cameras (empty vs pieces frames, visual hull, per-view silhouette widths) -> `calib/piece_profiles.json` |
| `park_guide.py` | free-drive guide into the parking pose with a live render (now vs target) |
| `servo_scan.py` | READ-ONLY dump of every servo's protection/torque registers and status |
| `joint_test.py` | staged load test (planner path stages or single-joint steps), logs load/current/temp/status per servo |
| `src/robot/calib_autocapture.py` | hands-free ChArUco capture; `--max_per_cell` forces coverage of the whole image |

| `yolo_pieces.py` | Andrew's YOLO11s detector (release `yolo11s-pieces-v1`) on both fixed cameras; each piece's (x, y) and type fitted from the boxes with the measured piece profiles (see "Finding a piece") |
| `white_balance.py` | brightness + white balance per fixed camera from the board's light squares -> `calib/camera_color.json`, applied on every grab and in the session cameras |
| `run.py relocate --to SQ` | find the piece with the cameras, then plan and run the move from where it actually stands |

`scripts/nov21/` holds the one-off helpers used today (camera snapshots, focus sweep, exposure lock, the two-view
ChArUco pose, board and hinge measurement, layout picker for the piece measurement, live browser views). Several have
paths of this PC and session hard-coded; they are kept as a record of how the numbers were made.

Shell prelude for the runner on this PC: `cd chess-bot-ik-real && source setup/env.sh && export MUJOCO_GL=egl PYTHONPATH=`
(EGL, not osmesa; PYTHONPATH emptied because Kripner's `chess` package shadows python-chess).

---

## Calibration results (files in `calib/`)

**Cameras (1280x720).** Autofocus OFF and exposure/white balance MANUAL on the fixed cameras (C920 focus 40, exposure
156; Sonix exposure 300). The C920 forgets its manual exposure VALUE across opens (keeps manual mode): set it on every
open (`scripts/nov21/grab.py`).

| Camera | RMS | fx | FOV | Distortion model |
|---|---|---|---|---|
| C920 overhead | 0.33 px | 939 | 69 x 42 deg | k1 only (views were central; the full model blew up at the edges) |
| Sonix side (`diagonal`) | 0.47 px | 517 | 102 x 70 deg | full (best held-out error) |
| wrist (global shutter) | 0.37 px | 493 | 105 x 73 deg | full |

**ChArUco print is scaled:** 7 squares = 199 mm -> 28.43 mm squares (not 30). Measure the print; every metric
number scales with it.

**Cameras <-> arm.** One ChArUco snapshot from both fixed cameras (two-view check: 0.2 mm on shared corners), then
12 free-drive jaw-tip touches. Joint offsets fitted (`calib/joint_residual_deg.json`): shoulder_lift +4.31,
elbow_flex +3.77, wrist_flex -11.68 deg; 3.9 mm rms, 5 mm leave-one-out. With the offsets, the arm's upright rest
reads exactly on its calibrated stops, which supports them. When a camera is bumped, re-locate it through the other
(unmoved) camera with one shared ChArUco snapshot: no new touches.

**Board** (`calib/board_model.json`, both views, all 81 lattice points + 49 individually refined inner corners):
square 27.25 mm, hinge gap 2.1 mm between ranks 4 and 5 (`setup.hinge_gap`), flat to 0.18 mm (the halves are 0.3 deg
apart), top 16.8 mm above the table, tilted 2.7 deg in the arm's frame (far edge ~10 mm higher; the arm stands on a
book; not compensated yet). Rank 8 nearest the arm (robot plays Black); the labels match the board's printing.

**Pieces** (`calib/piece_profiles.json`, one isolated white piece per type on squares chosen so no piece overlaps
another in either camera, fresh empty-board frame, locked exposure):

| Piece | Height (mm) | Narrowest radius (mm) |
|---|---|---|
| King | 53 | 6.1 |
| Queen | 50 | 6.6 |
| Knight | 40 | 5.1 |
| Bishop | 36 | 4.5 |
| Rook | 33 | 6.8 |
| Pawn | 28 | 4.1 |

Board-scaled defaults would have been king 56, pawn 30 with Kripner's proportions, and pawn grasps failed in the
sim at that size. Measuring the full start position fails: pieces overlap in both views.

**Parking pose** (`home_q_deg`, model degrees): the arm's own upright rest on its stops, read read-only from the
servos. First set to [8.79, -103.71, 87.62, -105.46, 11.93, -9.4]; after the power cut the wrist roll sat 92.5 deg
away and Jack declared that pose the parking pose: now [2.0, -103.7, 87.8, -105.2, -80.5, -9.5] (leave 6.4 s,
hover d4-e5 16.8 s, back 9.6 s, e7e5: all plan and pass the safety layer). Leaving it swings the wrist ~200 deg over the top: `workspace_z_m` = [0.002, 0.42], `workspace_xy_m` y_min
= -0.03 (the parked TCP sits 5 mm in front of the robot origin).

---

## Dry-run plans (stock arm, measured board + pieces)

OK: pawns on the a, d (across the hinge) and h files, knight, bishop, both rooks, queen, king, capture to the tray,
en passant, O-O and O-O-O (11.6-20.1 s each). FAILS: promotion (`carry: no clear transport path`; trays and spare
queen not taught yet). Leave parking pose 6.4 s, hover d4-e5 16.8 s, back 9.6 s at slow speed: all pass the safety
layer.

---

## Elbow

- 2026-11-21 13:09, first motion: during leave-home (slow) every joint tracked within 2-3 deg except the ELBOW, which
  followed to ~75 deg then crawled (~7 deg/s vs 23 deg/s commanded); at 21 deg behind the tracking monitor aborted
  and held. Log: `runs/20261121_130855/`.
- The twin's gravity torque at the elbow along that path is only 0.33-0.44 N.m (a healthy STS3215 is ~2.9 N.m at
  12 V); the shoulder carries up to 0.6 N.m in the same moves and tracked fine with the same gains.
- Earlier, during teleop, the elbow "failed outright" under a large moment arm (Jack).
- With power and torque off the elbow moves freely (no jam, no snag).
- `servo_scan.py`: the elbow's protection and torque registers are IDENTICAL to the other arm joints
  (Max_Torque_Limit 1000, Protection_Current 310, Overload_Torque 80 %, Protective_Torque 20 %, Protection_Time 200);
  status 0, 30 C, 12.3 V. So it is not a leftover gripper limit. The registers do explain "straight up failed":
  sustained load above 80 % drops the servo to 20 % torque.
- 13:19, `joint_test.py --path leave_home` (the failing path in 10 % stages, fastest joint 5 deg/s, 2 s holds,
  elbow ~3 deg/s): PASS out and back. Elbow lag 2.0-3.1 deg at the end of each hold, <= 4.0 deg while moving;
  Present_Load 104-164 (10-16 % of max) going out, matching the twin's 0.33-0.44 N.m (15 % of 2.94 N.m = 0.44);
  coming back the elbow load drops to 2-4 % (gravity helps) while the shoulder's rises to ~15 %. 32-33 C, Torque_Limit
  1000 throughout, status 0. So the elbow servo delivers its torque and the model's load is right.
- What differs from the failed run is SPEED: there the runner's slow mode (x0.25 of 1.6 rad/s) commanded the elbow at
  ~23 deg/s. Hypothesis: LeRobot's `max_relative_target` (6 deg) caps how far the goal may lead the measured position,
  and with P_Coefficient 16 a 15 % gravity load already costs ~3 deg of lag at rest; at speed the elbow needs more
  than a 6 deg lead gives, falls behind and never catches up. Next: the same path at increasing speeds to find the
  threshold, then decide between slower joint speeds, a larger `max_relative_target_deg`, or a higher elbow P gain.
- Speed sweep (same path, stages 25/50/75/100 %, 1 s holds; along this path the elbow moves at 0.56x the wrist flex,
  the fastest joint):

  | Run | Elbow speed | Elbow lag max | Elbow load max | Result |
  |---|---|---|---|---|
  | test_20261121_131921 | 2.8 deg/s | 4.0 deg | 196 | ok |
  | test_20261121_132533 | 5.6 deg/s | 4.2 deg | 192 | ok |
  | test_20261121_132715 | 11.2 deg/s | 3.5 deg (at 25 %) | 152 | false abort: one-tick wrist_flex temperature read of 103 C |
  | test_20261121_133422 | 11.4 deg/s | 4.3 deg | 188 | ok (rerun, with the safe connect) |
  | test_20261121_133540 | 17.0 deg/s | 4.8 deg (moving median 3.6) | 208 | ok |
  | test_20261121_133657 | 23.0 deg/s | 5.5 deg | 232 | ok |

  Speed is NOT the cause: at the failed run's elbow speed the elbow lags 5.5 deg, not 21. Every test also started with
  the wrist roll at +8..+13 deg and turned it ~100 deg (to -93) like the failed run, so a cable wound by the roll is
  ruled out too. What differs is TIME: the failed run came before the power cut, every passing run after it.
  Hypothesis (unproven, the failed run logged no torque limit): the elbow was still in the servo's overload
  protection from the earlier teleop failure (load > Overload_Torque 80 % for Protection_Time -> output limited to
  Protective_Torque 20 % = ~0.59 N.m, just above the 0.44 N.m gravity load: it could hold and creep at ~7 deg/s but
  not follow), and the power cycle cleared it. Check: rerun the runner's hover test now.
- The arm actually rests with the wrist roll at ~+12 deg (the -80.5 read was a glitch or a hand turn):
  `home_q_deg` = [-2.9, -102.8, 87.5, -105.1, 11.8, -9.5] so the runner recognises the parking pose.
- `joint_margin_deg` 1.0 -> 0.5: the planner's ready pose has the wrist flex at 93.8 deg and the return to parking
  passed 94.0 vs an allowed 93.9. Even so, a full e7e5 still touches the wrist's upper limit (94.4 vs 94.4): with the
  fitted -11.7 deg wrist offset every vertical grasp here sits within ~1 deg of the wrist's stop. Open: verify the
  wrist offset (the hover test: does the jaw hang vertical?) before adding headroom.
- 13:40, the runner's hover test (92 mm, slow) after the power cycle: COMPLETE, out of parking, over d4 e4 d5 e5 and
  back; elbow lag <= 4.3 deg, wrist flex <= 6.7 deg on the fast swing home (LeRobot's 6 deg clamp). Same runner, path
  and speed as the 13:08 failure: supports the latched overload-protection explanation.
- Accuracy from the run's own data and cameras: FK of the measured joints puts the tip 7-12 mm from the targets,
  mostly LOW (7-11 mm: shoulder/elbow sag a few deg under gravity with P = 16), 1-7 mm sideways. In the side camera
  the jaw tip sits on the projected target for d4, e4, d5, and the FK gripper axis lies along the real jaw, 2-3 deg
  from vertical: the -11.7 deg wrist offset is right.
  | failed hover run 20261121_130855 | 23.8 deg/s (runner) | 21.4 deg | (not logged) | aborted |

  Register reads on this bus glitch: single-tick temperature spikes (34 -> 44, 34 -> 103 C) with everything else
  normal. `joint_test.py` now aborts on the median of the last 5 temperatures and on an error status seen 3 ticks in a
  row. New `--path home`: one checked joint-space move back to the parking pose from wherever the arm holds.
  Jack: the motors are cool, the temperature sensor reads are faulty: the temperature check is OFF by default
  (`--max_temp` to re-enable); temperatures are still logged.

---

## Low hover: two planner bugs found by the safety layer

- 13:44, `hover-test --empty-board --height 0.035`: left parking fine, then the hover plan was REFUSED ("TCP z 36 mm
  below the floor 37 mm"); the arm held at the ready pose. Cause 1: with a low hover the planner transited AT the
  hover height, so the move from the ready pose (150 mm) dropped straight down at the board centre and turned a sharp
  corner; the smoothing overshot ~18 mm downward (a 25 mm hover dipped to 5.8 mm). Fix (`Twin.plan_hover`): low
  hovers transit at the normal ladder heights (92 mm) and descend vertically onto each square.
- Cause 2, then exposed: the ready pose has the jaw heading ~180 deg and the hover tried headings from 0 first, so the
  first 15 mm move spun the wrist roll 180 deg; the joint-space path between those poses bulged (TCP +16 mm, wrist
  flex 98.7 deg, past its 94.4 limit). Fix: try the headings closest to the present one first (the hover does not
  care about the jaw heading).
- Also: `planner_margin_deg` (new config key, ours 0.8; was a fixed 0.11 deg) keeps the planner's paths further
  inside the safety limits; the wrist flex sits within ~1 deg of its stop for vertical grasps here.
- `planner_margin_deg` 2.5 (0.8 was not enough): with 0.8/1.5 a full pawn move still took the wrist to 94.5-95.2 deg
  (vertical grasps next to the arm need more wrist flex than the hover); at 2.5 the planner tilts the jaw a few
  degrees where vertical does not fit and e7e5, a7a5, h7h5, g8f6, leave home and the low hover all pass (wrist
  <= 93.9). `clock` set false (no chess clock on the table; the long-arm config pressed one after every move).
- After both fixes, in the twin with the runner's own floor: low hovers at 35 / 25 / 15 mm reach exactly their
  height, wrist flex <= 94.0, roll stays -95..-88 deg; every check passes.

## The connect hazard and the bus

- 13:3x: after run 2's false abort the arm held at the 25 % stage (torque on). The next tool's connect ran LeRobot's
  `SOFollower.connect()`, whose `configure()` turns torque OFF on every servo while it rewrites their settings
  (its docstring: "we assume that at connection time, arm is in a rest position"). The arm went limp and fell back
  onto its stops; re-enabling torque then failed at the elbow (`Failed to write 'Lock' on id_=3 ... Incorrect status
  packet`), leaving base/shoulder/elbow on and wrist/roll/gripper off. A read-only check found it resting at the
  parking pose, no error status.
- Fix, `LeRobotDriver.connect()`: if any servo already has torque on, skip LeRobot's settings rewrite (they live in
  the servos' EEPROM), set every goal to the present position, then turn torque on only where it is off. A fully limp
  arm still gets `configure()`, with the goals set to the present position first. Affects the runner and every tool.
  First use on the arm (13:4x): connected with base/shoulder/elbow holding and the wrist limp; nothing moved.
- `joint_test.py` then refused its own plan: the return leg ended at the start pose, which sits ~0.3 deg beyond the
  shoulder's lower limit (the arm rests ON its stop: -104.2 vs limit -103.9). A move may start outside the limits but
  must end inside, so the return leg now ends at the start pose clipped into the limits.
- 13:5x: the next low-hover attempt found the arm limp at the parking pose (torque off on all six: power cycled or
  LeLab between runs), so connect took the limp path into LeRobot's `configure()`; its first torque-off write got
  "no status packet" from the shoulder (id 2) and aborted (LeRobot writes are tried once). Pings right after: 50/50 on
  every servo. The limp path now retries `configure()` up to 3 times (safe: the arm is already limp).
- Bus quality (read-only): 200/200 pings per servo at 12.2-12.4 V; `ik_chess/real/bus_stress.py` (30 s, ~55 000
  reads at 61 Hz, 3 servos holding): 0 failed reads, 8 odd values (temperature/voltage jumps on the two limp servos).
  The bus is clean at rest; the garbled packets (the 103 C read, the elbow's bad status packet) came while motors
  moved or fell: motor-current noise on the data line or a connector that misbehaves when the arm moves. Worth
  checking the 3-pin cables at the elbow and wrist.

## Finding a piece: silhouettes vs YOLO (14:00-14:15)

- The silhouette finder (`find_pieces.py`, empty-board reference + two-view hull + axis fit) said "white PAWN on d5,
  23.5 mm tall, 7.8 / 10.4 mm off centre". The piece was a QUEEN (50 mm). The empty reference was an hour old and the
  light had drifted (difference thresholds 62 / 39 vs 18 / 19 when fresh): the top of the white queen on light squares
  vanished from the overhead silhouette, so height and centre were both wrong.
- Andrew's YOLO11s release (`gh release download yolo11s-pieces-v1`; Ultralytics installed `--no-deps` into
  `.yolo_pkgs/`, AGPL, not in the venv). On the full 1280 px frames: tight boxes, wrong classes (overhead K 0.21, side
  Q 0.32). On a crop around the board (pieces twice as large at imgsz 640) and with the side camera rotated upright
  (rotation chosen from the extrinsics: world up points up): side Q 0.82-0.88 (right), overhead N 0.86 / K 0.71
  (wrong: it never saw a straight-down view).
- Location from the boxes: the box of a piece standing at (x, y) is predictable from the MEASURED profile (radius per
  5 mm slice + height) and the calibrated cameras, so (x, y) is fitted until the predicted boxes match the detected
  ones in both views (rms 2.4-2.8 mm). Type = the measured profile with the best box fit, minus a vote of 2.0 mm x
  confidence for the side camera's YOLO class (0.3 mm for the overhead's). d5 queen: queen, margin 2.1 mm over king.
  No empty-board reference needed, so lighting drift does not matter.
- Result (`runs/yolo_20261121_141404/`): white queen on d5, 1.0 / 1.3 mm from the square centre; the overlays put the
  fitted base on the piece in both views.

## Camera colour (14:12)

- The overhead C920 was locked at white_balance_temperature 2000 K (its minimum: blue/cyan) with gain 255 (maximum):
  the light squares clipped at 255 in all channels. The side Sonix: 4600 K under green-tinted room light (BGR of the
  light squares 195 / 247 / 187).
- `white_balance.py`: per camera, bisect brightness (overhead gain 127 at exposure 156; side exposure 229 at gain 0)
  until the light squares' brightest channel is 200, sweep the white-balance temperature (overhead 4300 K, side
  3300 K were the most neutral), then per-channel gains make the light squares neutral grey (side: R x1.37, G x0.86:
  the green tint a temperature cannot remove). Saved in `calib/camera_color.json`; `find_pieces.grab` and the
  session's cameras (`cameras.open_rig`) set the controls on open and apply the gains to every frame.
- The silhouette finder's empty-board reference must be retaken after this (`find_pieces.py --save_empty`).

## Reach (14:10, `scripts/nov21/reach_map.py`, `runs/reach_queen_d5.txt`)

Queen from d5 to every square, planned on the twin and checked by the safety layer:
```
1 x x x x x x x x      rank 1: 372-388 mm from the arm base, no IK for any heading/tilt
2 O O x ! O O O O      c2: placed but the twin's check found it not standing on c2; d2: wrist flex 94.4 deg (limit)
3 O O O O O O O O
4 O O O O O O O O
5 O O O . O O O O
6 O x O O O O O O      b6: same twin check as c2
7 O O O O O O O O
8 O O O O O O O O
  a b c d e f g h
```
For a game the robot (black) must reach every square: rank 1 needs the board ~25 mm closer to the arm, or the arm
moved toward the board, or a longer reach (tilted grasps already tried).

## First real grasp: Qd5-a2 missed (14:18, `runs/20261121_141803/`)

- Detection was right (queen on d5, 1.3 / 0.7 mm off centre; the measured position's rings sit on the real queen in
  both camera videos). The plan was right in the twin: the planner's TCP is the FIXED pad, placed 2.8 mm off the
  piece surface (TCP 13 mm from the queen's centre), and the arm got there (measured vs commanded TCP 2-3 mm).
- The jaw closed to -9.2 deg (fully closed) instead of stalling at the planned -2.5 deg: "closed on nothing", abort,
  torque held. The queen was not touched. Side camera: the jaws came down beside the queen.
- Drawing the twin's gripper (FK of the logged joints) into the recorded overhead and side frames shows the model
  gripper visibly offset from the real one at the hover above d5 and at the grasp, so the arm <-> camera model is off
  by more than the grasp tolerance at this pose (far reach 260 mm, tilted jaw, wrist roll -155 deg); the touch fit was
  ~4-5 mm near the vertical poses it was measured in.
- Not a moved arm: the arm base and the side camera are where they were since 12:53 (phase correlation of the base
  region in every run's first side frame: < 0.4 px).
- Grasp tolerance (fixed pad 2.8 mm off the piece, jaw opened 9 mm beyond the diameter): about -2.8 / +6 mm along the
  jaw axis, roughly the piece radius (6-8 mm at a queen's grasp height) across it. An open-loop arm with a 4-5 mm
  model needs a closer look before closing: the wrist camera (it sees the queen clearly between the jaws in the
  recording) measures the piece relative to the gripper, which cancels most of the arm model error.

## Wrist hand-eye calibration (14:30-15:00)

- Tools: `handeye_capture.py` (hands-free, headless: views save themselves when the arm is still and the pose is new;
  browser preview), `run.py handeye-auto` (the ARM replays the most varied hand-held poses itself: straight joint
  moves, twin collision check, >= 40 mm above the sheet, via the ready pose when blocked, safety-validated),
  `handeye_fit.py` (bundle adjustment of the camera mount, the sheet pose and shoulder-lift / elbow / wrist-flex
  corrections; then the fixed cameras' photos of the same sheet measure their registration against the arm),
  `apply_handeye.py` (joint corrections + ONE rigid correction for both fixed cameras and the board model + mount).
- First try: the sheet was carried in front of a still arm (25 views, identical joints). The tool now saves a view
  only if the ARM moved.
- Hand-held free drive (100 views): every view carries ~2 deg of noise (relative rotations from FK vs from the camera
  disagree by 2.2 deg median, not tied to any joint; ratio 1.000, so no scale or sign error); split halves put the
  mount 10-18 mm apart. Hand forces bend the plastic links. Not usable for a grasp-grade calibration.
- Checked and ruled out on the way: the sheet moving (side camera: 0.1 mm), the camera riding on the moving jaw (the
  jaw opening 15 deg does not move the view: the camera is on the fixed jaw), joint sign flips, sheet scale, link
  lengths (+-10 mm free: no improvement).
- Self-driven capture 1 (24 views, x0.25): per-view noise 0.8 deg. Fit: 22.7 px rms with the arm model as it is,
  7.4 px (~3 mm) with corrections shoulder lift +0.3, elbow +2.8, wrist flex +4.6 deg. Both fixed cameras put the
  sheet ~21 mm (13.5, -16.2 mm, 3.5 deg) from where the arm puts it, agreeing with each other to 1.5 mm.
- Check on the failed Qa2 recording: projected into the wrist frames, the fixed-camera queen sits a queen-width
  beside the real one; after the correction (computed from the sheet only) it sits on it. That is the grasp miss.

## Full speed broke the wrist (14:53, `runs/20261121_145314/`)

- Every run before was x0.25. The first x1 run aborted 1.2 s into leave home: "tracking error 25.6 deg". At x1 leave
  home asks the wrist flex for 92 deg/s (the 1.6 rad/s cap, a long-arm default) while it lifts the gripper; the
  servo overloaded (80 % torque for 200 ms), and `Unloading_Condition` 44 includes overload, so it switched its torque
  OFF. Read-only scan afterwards: all servos torque off, status 0, 33-36 C.
- The process then crashed (core dump) and lost the joint log: the recorder now flushes it every 10 ticks and at an
  abort.
- `max_speed_rad_s` 0.8 (46 deg/s) in `calib/ik_real.json`: x1 leave home now peaks at 46 deg/s on the wrist flex,
  what x0.25 runs did all day.

## Applied, checked by a hover, and the droop it showed (15:01-15:12)

- `apply_handeye.py runs/handeye_20261121_150056/fit.json` (50 self-driven views): joint corrections lift +2.97, elbow
  +2.14, wrist flex +5.16 deg; both fixed cameras and the board model moved by one rigid correction (26.6 mm, 5.9 deg,
  mostly a tilt); mount saved; `home_q_deg` shifted by the same joint corrections (the same physical rest now reads
  differently). The board is ~23 mm closer to the arm than the touch calibration said: rank 1 (a1, b1, h1) plans now.
- The tilt was the weak part of the solve (shoulder-lift offset and sheet tilt are nearly degenerate when the base only
  swings -30..+17 deg), so a 30 mm hover over d5, a1, a8, h8, g2 checked it on the arm: it "looked great", and in the
  wrist frames the model's square lattice (calibrated mount + corrected FK) sits on the real squares at every stop.
- The log of that hover shows the arm itself settling short at full reach: TCP 13 mm low and 7 mm short at a1 and g2
  (elbow / shoulder lift 2.3-2.4 deg below the command), 3 mm at d5, < 1 mm on the near side. The servos run P=16 and
  settle short under gravity. `Replayer` now adds an integral correction while the plan holds a pose (gain 0.05 per
  tick, at most `hold_correction_deg` 4 deg per joint, fading x0.9 per tick once the plan moves): on a mock arm that
  settles 2.3 deg short, the error goes from -2.30 to -0.03 deg.
- The jaw now holds still 0.5 s (plan time) at the grasp pose before closing (`twin.PRE_CLOSE_S`).
- Live detection after the colour fix: white queen on d5, YOLO says Q from BOTH cameras (overhead 0.82, side 0.78).

## Grasping the queen (15:17-15:30)

- 15:17 (`runs/20261121_151732/`): snap onto the parking pose, plan, execution all fine; the jaw arrived where planned
  (measured TCP 0.6 mm from the command; fixed pad 11.6 mm from the queen's centre = crown radius 8.3 + 2.8 mm
  stand-off) but at 40 mm up: the planner's grasp-height table (tuned on the simulator's pieces) put the pads on the
  rounded crown; it slipped out and the queen fell. `setup.grasp_h_frac {"queen": 0.6}`: TCP 30 mm above the base
  (twin: grasp holds, nothing knocked, best placement of 0.35-0.8).
- 15:24 (`runs/20261121_152400/`): the jaw met the queen at -2.8 deg and stalled at -3.1 (the queen in the jaw in the
  wrist and side videos), but the check called it "closed on nothing": it wanted the real jaw >= 1.4 deg MORE OPEN than
  the twin's stall (-2.3); the real jaw closes a little further (pads, percent gripper mapping). Misses close to -9.4.
  The check is now: holding if the jaw stops above halfway between the twin's stall and the closing command.
- The same log: the plan kept closing the jaw to -9.7 deg after contact, 6-7 deg of squeeze, i.e. the gripper at its
  50 % torque limit with its overload trip at 25 % for 200 ms (Jack's call: "you only need a LITTLE bit of force").
  The replayer now detects the stop (measured jaw still for 4 ticks while the command is past it) and holds the jaw
  command at contact - 2 deg (`grip_squeeze_deg`) until the plan opens it.
- 15:32 (`runs/20261121_153226/`): "holding a piece", but the squeeze limit never engaged (it waited for the jaw to be
  still; under the rising force the pads compressed and the jaw crept 0.2 deg/tick). Log: contact at -1.4 deg (t 22.25),
  command driven to -9.6 while the jaw crept to -3.2 (6.4 deg squeeze), held 0.5 s through the grasp check, then at
  t 23.68 the jaw snapped to -5.4 and the TCP dipped 3 mm: the queen squirted out ("it flew out of your hands"). The
  plan's carry angle (-2.4, the twin's stall) would also have been looser than the real grip. Now: contact = the jaw
  follows the closing command at < 40 % of its speed for 2 ticks; from then the jaw command is held at contact - 1 deg
  (`grip_squeeze_deg` 1.0) for the whole carry, until the plan opens it. On the 15:32 log: contact at t 22.38, -1.6 deg,
  held at -2.6.
- 15:36 (`runs/20261121_153648/`): the first contact detector was broken: the servo starts moving the jaw a tick or
  two late, so at the very start of the closing the jaw "followed at < 40 %" and it declared contact at 5.8 deg (open)
  and held the jaw open; the queen was never gripped, and the grasp check passed an open jaw. Fixed: contact only
  counts after the jaw has closed >= 1.5 deg; the grasp check also needs the jaw to have closed >= 2 deg. Checked
  this time BEFORE the arm: the detector on the 15:24 / 15:32 / 15:36 logs (contact -1.25 / -1.55 / none), and the
  real Qa2 plan streamed through the replayer to a mock gripper fitted to the logs (late start, lag, contact -1.4,
  pad compression 0.22 deg/deg): contact -1.5, held at -2.5 for the carry, released at a2; with no piece it aborts.
- The release pulled the piece off centre (Jack, after 15:47 and 16:01). Logs: right after the jaw opened, the
  planner's retreat (the place column reversed, re-tilting, DEFERRED and blended into the way home) dipped the TCP
  ~7 mm, and gravity made the P=16 arm overshoot downward by ~10 mm more (elbow +3.7 deg past the command), 8 mm
  sideways: the jaw swept back through the queen. `RecSkills.place` (real arm only): from the actual release pose,
  slide the fixed pad 3 mm away from the piece (`RELEASE_SLIDE`), then straight up at the release tilt as its own
  segment. Twin: d5-a2, a2-d5, d5-a1, e7-e5, d5-h8 dip 0.0-0.3 mm (was 7-8 mm); g2 still falls back to the column.
  A first version re-solved the release pose at the plan's nominal tilt (8 vs the real 16 deg) and flipped the arm's
  configuration (wrist flex 131 deg); the safety check refused it in the twin.
- `confirm_real: false` in `calib/ik_real.json` (Jack): `--execute` is the go-ahead, no typed confirmation, and at
  the end torque stays on (holding the rest pose) instead of a release prompt.
- Near-misses on the way: the arm put back on its rest by hand sat 4.4 / 3.2 deg off the parking pose (base); the
  planner treats only < 2.9 deg as parked and found no path. Every run now snaps onto the parking pose when > 1.1 deg
  off (a small checked joint move).

## One queen found twice: per-class NMS (16:08, `runs/relocate_20261121_160815/`)

- `relocate --to a2` stopped with "2 pieces match": the d5 queen came out twice, 1 mm apart. YOLO's NMS is per
  class, so one piece left two near-identical boxes with different guesses in each camera (overhead Q 0.68 + K 0.52,
  side Q 0.79 + B 0.55, IoU 0.94 / 0.93), and the pairing made two pieces of them. Of today's 19 saved frame pairs,
  12 had a second overhead box; it became a second piece when the side camera doubled too (16:06, 16:07, 16:08).
- `yolo_pieces.py` now runs class-agnostic NMS (one box per object, its most confident guess). On all 19 frame pairs
  the duplicates are gone and every piece keeps its square and type; the 16:08 frames give one white queen on d5,
  3.8 / 3.4 mm off centre.

## Merged with the newer simulator (17:00-17:30)

- `nov21` was built on `ik-real` from Nov 17; its simulator/planner core was 220-237 commits behind `ik-chess`,
  `ik-release`, `ik-motion`, `ik-reach`. Andrew's `nov21-int` already merged all of `nov21` (to 80e107af) with the newer
  simulator plus his rig work (grasp heights from the measured profiles, release diagnosis switch, servo/sag models,
  release tests). Merged `origin/nov21-int` into `nov21` (1614a72f, no conflicts).
- `run.py --old`: runs the pre-merge code exactly (branch `nov21-old` = 7b7384e7, checked out in
  `../chess-bot-ik-old` with its own calib/; YOLO weights, `.yolo_pkgs`, `third_party`, `.venv` linked from here).
- The refiner bug (pre-merge too): the planner unpacks `est, score = refiner(...)` and our twin returned just the xy,
  so est = x and score = y: a "238 mm shift" the planner rejected. EVERY grasp was planned at the square centre and
  the cameras' measured positions were never used. The queen (2-4 mm off centre) still worked; the 16:51 pawn (6 mm
  off) could not be planned. Now (xy, 1) for a measured piece: the twin refines onto it (pawn d5-d4/e4 from 6.2 mm
  off: placed 1.7 mm; queen d5-a2: 0.9 mm, was 11.1). `--old` keeps the bug (it is the old code).
- Adapted to this rig: `setup.jaw_mu` 0.8 (rubber band over the pads; the simulator's 0.3 is for bare printed pads and
  the twin lost the pawn during the lift at 0.3), sets IK_JAW_MU before the scene is built; `setup.grasp_h_pref`
  {queen 0.6, pawn 0.7}: PREFERRED heights, the merged grasp-height chooser picks the flat contact band nearest to
  them (queen 27.5 mm, pawn 17.5 mm; our exact 0.6 / 0.7 were "steep contact!"); `grasp_h_frac` stays for exact overrides.
- Twin check, merged + adapted: pawn d5-d4 / d5-e4 / centred / other offset, e2e4 and e7e5 in the full start
  position, queen d5-a2 and a2-d5: all plan, all pass the safety check.
- Known failure inherited from `nov21-int`: `test_session.py::test_dry_run_never_builds_or_needs_a_driver` (long-arm
  config, e7e5: "jaw closed on nothing"); it fails identically on a clean `nov21-int` checkout.

## Wrist camera recentres the grasp (17:40)

- `relocate` on the real arm now hovers over the piece's square (92 mm, `wrist_look_height_m`), looks with the
  wrist camera and measures where the piece stands (`wrist_look.py`), then grasps there (`--no-wrist` skips it).
  Camera pose: the twin's FK at the measured joints, mapped from the merged twin's tilted scene frame back to the real
  frame (checked: identical to the pre-merge poses to 0.01 mm), times the hand-eye mount. Position: YOLO boxes on the
  whole frame in all four orientations (class ignored: the wrist view is far from YOLO's training views; tight crops
  found nothing), the one overlapping the measured piece's predicted outline (IoU >= 0.3), and (x, y) fitted so the
  measured solid's box matches it. Accepted if the box fit is <= 3.5 mm and the answer is <= 12 mm from the fixed
  cameras' estimate; otherwise the fixed cameras' estimate is kept. The annotated frame goes to the run folder.
- Offline check on the 16:20 pawn recording: from the fixed cameras' estimate AND from a guess 5 mm off on purpose,
  the same answer: (8.2-8.7, 239.5-239.8) mm from the 92 mm hover (box fit 0.8-0.9 mm), (6.7-7.0, 239.2-239.5) mm
  close up (2.2 mm); the fixed cameras said (5.2, 239.5).
- (A wrong video-frame offset of 1.1 s in my own analysis scripts made earlier overlays look misaligned: the joint
  log and the videos share the recorder's clock, frame = t x fps.)

## The merged replayer's cross-track check stopped the snap (17:55, `runs/20261121_175505/`)

- First real run on the merged code: the snap onto the stored parking pose (a 0.6 s joint move at the rest) was
  aborted by the new cross-track backstop ("10.0 mm off the planned configuration"): the elbow rested at 85.45 deg,
  4.2 deg short of the stored 89.64, was commanded toward it, moved 0.7 deg and stopped (a stop, a cable or the book
  edge). The pre-merge replayer had no such check and would have kept pushing the elbow against it.
- Fix (`cli.adopt_measured_rest`): a resting arm within `adopt_rest_deg` (8 deg) of `home_q_deg` parks where it is for
  that run (the twin is built around the measured rest: widened ranges, park pose, limits), so the planner leaves from
  and returns to it and nothing pushes into a stop. Farther away (an aborted run) the session still goes home first.
  Mock run from the logged 17:55 rest: leave home, hover, wrist look, pawn d5-d4, back to the same rest, all through the
  new replayer's pacing and cross-track checks.
- 18:15 (`runs/20261121_181559/`): leave home aborted at 10.2 mm cross-track. The pan rested 9.05 deg off (over the
  8 deg adopt limit) and the droop in leave home (elbow -2.5..-3 deg, lift ~1.2, flex ~0.8) is more than the fitted
  sag model predicts (elbow -1.5..-1.85, lift 0.1-0.27, flex 0). Turning `sag_compensation` on was tried and NOT
  validated: the MockDriver follows the feed-forward exactly, so the mock reports the full feed-forward as cross-track
  (it needs a droop model before it can judge this). Left off; open item.
- 18:17 (`runs/20261121_181755/`): the same pawn d5-d4 with `--old` (pre-merge code, no `--slow`): clean.

## A whole game: `run.py play --old --execute` (18:30-18:45, branch nov21-old)

The game runs on the pre-merge code (`--old`, `../chess-bot-ik-old`, branch `nov21-old` at 1c83835f, on origin since
2026-11-22):
that is the code that moved this arm cleanly all afternoon. `ik_chess/real/play.py` there:
- You play White on the board, the robot Black: Stockfish 16 (`chess-bot/third_party/stockfish`), `--elo` (UCI_Elo,
  1320-3190, default 1500), `--think` s per move. Enter hands the turn over (or type the move); q stops (the arm
  stays, torque ON) and prints a `--fen` to go on from.
- Reading the board: the overhead camera only, Andrew's YOLO11s boxes (class-agnostic, board crop) put on squares by
  fitting the measured piece solids through the calibrated camera. Occupancy + colour only, never the type (the game
  knows the types). The colour is the brightness of the middle of the box (Lab L), with the threshold calibrated on
  positions the game knows (the start, after each robot move). Checked on the reset start position (18:30): all 32
  pieces on the right squares, colour 32/32 (white 108-208, black 21-70, threshold 89); YOLO's own letters had the
  colour of 4 wrong and the two-camera pairing found only 24 of 32 (its types were mostly wrong).
- Your move = the legal move whose resulting position matches the read on all 64 squares; two legal moves always
  differ on >= 2 squares, so a clean read is taken without asking, anything else lists the closest fits.
- After every robot move the board is read and compared; a mismatch waits for a fix by hand.
- Handed to you: a move the planner finds no safe way to do, the rest of a move an abort stopped (then the arm goes
  home on Enter), a capture once the graveyard is full, the queen swap of a promotion.
- Graveyard: the right-hand tray slots fell on the cutting board with the ChArUco target, so only the grey mat left
  of the h-file is used (`setup.tray_sides [-1]`, 3 x 4 slots, all reachable); the twin's tray holds only the
  robot's own captures (`setup.human_keeps_captures`: you keep the pieces you take). The robot can make 9 captures.
- Dry runs on the twin (full board): every Black move of a Ruy Lopez (incl. O-O), a Scandinavian (Qxd5, Qa5) and a
  QGA (dxc4) planned, 4-10 s each, 8-15 s of motion. `run.py play --old` without `--execute`: you type both sides'
  moves, the twin plans the robot's.

## Game 1 and what it showed (18:45-18:50, `runs/20261121_184503/`; fixes on nov21-old 6cff2f67 + 52056ec6)

1. Nf3 g6 2. d4 Bg7 3. c4 Nf6 4. Nc3 O-O (stopped in O-O). Every robot move ran at x0.24 (35-60 s): one stretch of
each plan is over the 0.8 rad/s cap and the whole plan is slowed. Analysed from the three videos and `joints.jsonl`
(frame = t x 15 on the recorder clock):
- **The wrist camera housing hit the robot itself**, twice: t = 269.5-272 s (placing the king on g8, wrist roll 1.9:
  the bracket leaned on the base, someone pointed at it) and t = 289.7-292 s (carrying the rook h8 -> f8, roll
  0 -> +2.08: the housing pressed into the shoulder housing; elbow 0.73 rad measured against 0.93 commanded, abort
  "tracking error 17.1 deg"). Rank 8 is right in front of the base, the arm is folded tight there, and the planner
  treats wrist roll and roll + pi as the same jaw heading: true for the jaw, not for a housing on one side of it. The
  old twin had no housing, and its clearance never checks the arm against itself.
- Jack's camera is not the official hex-nut mount the new simulator models (`src/robot/wrist_hw.py`): the hand-eye
  puts the camera centre at (3, 49, -68) mm in the gripper frame, 52 mm from the official lens and 14 deg off its
  axis, beside the fingers about 30 mm above the tips. The housing's outline, back-projected from the overhead frame at
  t = 43.5 onto its back plane: about 50 x 44 mm, the lens off-centre in it.
- Fix: `setup.wrist_housing` (a box in the camera's own axes around the measured outline + 3 mm, a bracket capsule)
  becomes collision solids on the twin's gripper (`real/wrist_housing.py`, scene geoms `wristmount_*`).
  `motion.Clearance` checks them against the base, shoulder, upper and lower arm (5 mm extra margin) on every path,
  and against pieces and board like the rest of the gripper. Checked against the video: at the real stall poses the
  model reads -6 to -19 mm (contact), at t = 271.4 -10.5 mm (the bracket on the base), parked and through the whole
  g6 move >= 30 mm. Re-planned game 1 + Ruy Lopez + Scandinavian + QGA: 21/21 Black moves plan, the housing stays
  >= 29 mm from the arm along every tick, the wrist roll now stays in -2.69..+0.59 (it went to +2.08).
- Backstop joint limit, as Jack asked: `wrist_roll_max_deg` 57 caps the roll in the planner's IK and in the safety
  limits (plans past it are refused before anything moves).
- **False grasp miss** (Nf6, t = 181): the knight, turned sideways during g6, stopped the jaw at -6.4 deg; the twin
  expected -0.8 (a round knight) and the plan closed to -9.74, so the midpoint rule (-5.3) called it a miss. Every real
  miss today ended at -9.25 with the command at -9.74 (14:18, 15:17, 16:06, 16:20); every real hold at -1.9 .. -4.9.
  Fix: a jaw that stopped more than 2 deg short of the closing command holds something.
- **The g8 knight was turned during g6** by a loose servo-cable loop hanging from the arm onto g8/h8 (overhead t = 40-46).
  Hardware: tie it up along the forearm.
- **Board-check false alarms**: (1) hands over the board while it was read (t = 20, 136, 207; after the Nf6 abort the
  board was read while the knight was still being put on f6 by hand); (2) the sideways knight: YOLO on the upright crop
  boxes nothing there even at confidence 0.05, the crop turned 90 deg finds it (0.63); (3) the colour from the middle of
  the YOLO box mixed in the board behind small pieces (the f7 pawn read L = 214, "white"). Fixes: colour sampled on the
  piece's projected axis (30-75 % of a pawn's height): white >= 202, black <= 117 over 95 pieces of three frames (the
  box middle overlapped by 90); a read that disagrees is repeated on a fresh frame with YOLO in all four rotations; after
  an abort the board is read only once the person says the move is finished. Replayed on game 1's quiet frames: 14/16
  match the position (the other two: a hand on the board, Nc3 being played).
- Follow-up 52056ec6 (found by a 3-game simulated check of 6cff2f67: most queen moves failed verify_target): the housing
  had the gripper's contact flags, so the twin's physics pushed the held queen, and as a plain minimum in the clearance
  it changed which jaw heading "had most clearance" (Qd7: 3.7 mm from b8 made another heading win, and the twin's queen
  fell out of that grasp). Now the housing has no contacts in the physics and only vetoes: it counts when closer than
  2 mm to a piece or the board (7 mm to the arm, with the 5 mm self-margin). Qa5 and Qd7 plan again; the four lines
  above 21/21, housing >= 30 mm from the arm, roll <= +0.76. Qd7 after e5 d6 Bg4 planned in one session fails with the
  pre-fix configuration too: an existing twin queen problem, handed to the player in a game.
- Not done: per-segment retiming (the x0.24 slow-down of whole plans).

## Learnings

1. Measure the geometry per setup from the cameras (board AND pieces); never derive piece size from the board.
2. Lock autofocus, exposure and white balance before any photo you will compare; set them on every open.
3. A dense start position is not measurable by silhouettes from two oblique cameras; isolate one piece per type.
4. Print scale matters: measure the ChArUco across many squares (199 mm / 7), not one square.
5. Limp free-drive touches are good to ~4-5 mm; joint offsets need varied poses and priors (flat sheet, vertical
   jaw) to be stable.
6. The sim model's joint ranges are not the real arm's; joint offsets must shift limits and readings alike.
7. The runner's design choices for the long arm (rotated parking pose, 5.5 mm arm raise, 0.30 m box) are rig
   settings, not constants.
8. Weak joints show up as tracking aborts; the safety layer did its job (hold, torque on). Check the servo's own
   registers (read-only) before changing anything.
9. LeRobot's connect assumes the arm is at rest and drops torque: never reconnect while the arm holds a pose
   elsewhere unless the driver keeps torque on (fixed in `LeRobotDriver.connect`).
10. Register reads can glitch while motors work; act only on repeated readings.
11. A silhouette method that needs an empty-board reference breaks within an hour of lighting drift; a learned
    detector's boxes plus the measured piece sizes give the 3D position without one.
12. Off-the-shelf piece detectors: trust their boxes more than their classes on a new rig; crop to the board and
    rotate the views upright before trusting either. The view closest to the training angle votes on the type.
13. Check the cameras' white balance and gain, not just exposure: "locked" settings can be locked at a bad value.
14. Calibrate with the arm holding its own poses, not hand-guided: hand forces bend a plastic arm by degrees.
15. A touch calibration with the jaw vertical can fit its own touches to 4-5 mm and still be 2 cm off elsewhere;
    check it from a different direction (here: the wrist camera on a fixed sheet).
17. Grasp heights and grasp checks tuned in simulation need a real-piece check: the real jaw grips a little tighter
    than the twin's, and a rounded crown is not a grip.
18. Position-controlled grippers squeeze in proportion to how far the command is past the piece: stop the command a
    little past contact instead of driving it to fully closed.
16. Speed caps are per arm. The stock SO-101 at 12 V with P=16 cannot do the long arm's 92 deg/s on the wrist
    under load, and its servos turn torque OFF on overload.
19. A detector unsure of its classes needs class-agnostic NMS, or one object comes out once per guessed class.
20. An add-on on one side of a symmetric gripper (a camera housing) makes wrist roll and roll + pi different moves:
    model it in the twin and check the arm against itself, not only against the world.
21. Judge a grasp against where an empty jaw actually ends on the real arm, not against the twin's stall for a round
    model of a piece that is not round.
22. Read a piece's colour where only the piece can be (its projected axis), not in the middle of its detection box; and
    never read the board while a hand may still be on it.
