# Running the IK chess player on the real SO-101 (issue #28)

> Chess clocks removed 2026-12-05 at the user's request: the robot presses no clock and the sim has none. Mentions of clocks below are historical (kept as the record of earlier results) unless a section says otherwise.

From an empty table to a filmed game. Written for someone who has not touched this project. Every command is run
by YOU: no agent ever moves the arm. Read section 0 before anything else.

Code: `ik_chess/real/` (entry point `ik_chess/real/run.py`; file map in [`../real/README.md`](../real/README.md)). Tests that need no hardware: `ik_chess/real/tests/`.
Tracking: issue [#28](https://github.com/flhkl1/chess-bot/issues/28), PR [#38](https://github.com/flhkl1/chess-bot/pull/38).

Related and where to read more:
- the **test ladder** is section 7 below; the **demo video** guide is [`DEMO_VIDEO.md`](DEMO_VIDEO.md);
- the sim player and planner (#28, #33): [`../README.md`](../README.md), [`REPORT.md`](REPORT.md);
- board geometry and `board_model.json` (#35): [`../../docs/board_geometry.md`](../../docs/board_geometry.md);
- the wrist probe and calibrated uncertainty (#21, PR #25): `src/pieces/probe/`;
- the extended arm (#31) and print kit (#32): [`../../hardware/so101_extended_print/README.md`](../../hardware/so101_extended_print/README.md), `src/robot/arms/README.md`.

## 0. Read first

**Safety rules (non-negotiable)**
1. Hand on the power switch for every new motion. Cutting power makes the arm FALL: hold the forearm with the other
   hand when you do, and keep fingers out of the elbow and shoulder.
2. The software e-stop is Space, Esc, q or Ctrl-C while the arm moves, or `touch ESTOP` in the directory you ran from.
   It makes the arm HOLD its present pose (it does not cut torque). It is not a substitute for the power switch.
3. Everything defaults to a DRY RUN (plan only, no serial port opened, no camera opened). The arm moves only with
   `--execute` (or `--hover`) AND after you type `MOVE THE ARM`.
4. Climb the test ladder (section 7) in order. Do not skip a rung because the previous one "looked fine".
5. Keep the board clear of hands, cables and the phone you film with while the arm moves.
6. Torque off (hand-guided steps) makes the arm limp: support it, it drops.

**How the software is built (so you know what you are trusting)**
The sim planner (`ik_chess/player.py`, `motion.py`: IK + collision checks against a MuJoCo model) runs unchanged on a
"twin" of the arm and the board. The result is a list of joint targets, one per 20 ms. A separate safety layer
(`real/safety.py`) checks the WHOLE list before anything is sent: joint limits (the arm's own LeRobot calibration range
minus 1 degree), a speed and a per-tick step cap, a workspace box for the gripper tip, and, in hover mode, a height floor
and a locked gripper. If any check fails nothing moves. While streaming it checks the measured joints against the command
(tracking error aborts if the arm is blocked), has per-segment timeouts, and checks the real jaw after each grasp (jaw
closed on nothing = abort, the arm holds).

**Honest status (what has and has not been verified)**
- Verified without hardware (63 unit tests, 4 of them on real photos): layout from `board_model.json` for both robot colours, all 64 squares to 0.1 mm;
  touch refinement; safety checks; replay with a mock arm (e-stop, tracking error, missed grasp, timeouts); dry-run, hover
  and slow modes; reading the human's move and verifying the robot's move from synthetic overhead images; hand-eye solve
  on synthetic data; the wrist piece locator on a synthetic frame.
- NOT verified on a real arm, by anyone: everything in sections 4-8 is untested on hardware. The numbers you get on the
  test ladder are the first real measurements. Report them (issue #28).
- The extended-arm planner fix (commit cc0647f6 of the sim branch) is merged here: e7e5 plans on the extended arm. Other move
  types (capture, castling, en passant, promotion) are only partly verified in the sim by the planner agent: rung 0 below
  tells you per move; a failing plan sends nothing. Each planned move now starts from and ends at the planner's parking pose
  `HOME_Q` (the regular SO-101 rest: facing forward, folded on its stops); put the arm there (gently, by hand, power off) before the first run.
- Reading the human's move: the overhead camera's piece recogniser (section 8.5) reads the position, the rules layer picks the
  legal move, and you confirm. Image differencing + keyboard is the fallback.

## 1. Time budget (rough, first time)

| Step | Time |
|---|---|
| 2. Hardware: print, build, power, mount, cameras, clock, tray | 1.5 days (6.5 h print, 3-4 h assembly, 1 h mounting) |
| 3. Software setup | 30 min |
| 4. Calibration (lenses, extrinsics, joints, hand-eye) | 3-4 h |
| 5. Board measurement and touch verification | 45 min |
| 6. Teach clock and tray | 20 min |
| 7. Test ladder (rungs 0-9) | 3-4 h |
| 8-9. A filmed game and retakes | 2-3 h |

## 2. Hardware

### 2.1 The arm (EXTENDED SO-101)
- Print kit: `hardware/so101_extended_print/` (start with `PRINT_DAY.md`; two printed parts differ from stock: upper arm and
  forearm, +50 mm each; also the fit gauge and the wrist-camera mount). Assembly notes: `ASSEMBLY.md` there. Not test-printed
  by us yet: gauge-test the servo pocket first.
- Servos: your 12 V STS3215 (30 kg.cm, magnetic encoder). The whole bus must be one voltage: all six servos on 12 V, a 12 V
  supply for the controller board, never 7.4 V and 12 V mixed. Set servo IDs 1-6 (`lerobot-setup-motors`, one servo at a
  time) if a servo is new.
- Software is stock LeRobot `so101_follower`: no code change.
- Torque note: the longer arm loads shoulder and elbow more; if a joint buzzes or sags, stop and check supply voltage first.

### 2.2 Placement (do this carefully: everything else is measured from it)
- **Arm base:** centred on ONE side of the board, clamped to the table with both clamps (rigid: a shifting base invalidates
  every calibration). The shoulder-pan axis should be 60-75 mm from the near edge of the playing area (the sim layout uses
  0.0388 m axis offset + 70 mm; see `ik_chess/geometry.py layout_for`).
- **Robot colour:** the sim planner assumes the robot sits on its own side: it plays BLACK with rank 8 nearest the arm
  (default). To play White, put the arm on White's side and set `robot_color: "white"` (`--robot-color white`); the code flips the
  square naming by 180 degrees. Say it explicitly every time: the board model cannot know which side the arm is on.
- **Board:** flat and clamped or taped down so it cannot slide (use rubber feet or double-sided tape). Measure the board
  thickness with calipers. Measure one piece set: king height and pawn base width (the config key `piece_scale` scales the
  sim pieces: scale = your king height / 63 mm).
- **Graveyard tray:** one shallow tray on each side of the board, within reach, slots in 3 columns by 6 rows (defaults in
  `Layout`). Row 1 (nearest the arm) fills first. Put each side's SPARE QUEEN in slot 0 of its tray before the game (needed
  for promotion; the planner puts captured pieces in slots 1, 2, ...). Teach the positions (section 6).
- **Clock:** on the table beyond the board's far side or beside it, within reach of both buttons with the closed gripper,
  buttons along the x axis (White's button on the -X side as seen from the arm base). Measure the clock height.
- **Cabling:** USB cable strain relief away from the arm's swing. Route the camera cables so they cannot snag.

### 2.3 Cameras
- **Overhead camera:** keep the existing one (about 66 degrees elevation looking at the board). Rigid clamp, tape the cable,
  fix focus (disable autofocus: a focus change changes the focal length and breaks the calibration).
- **Diagonal camera:** the team's existing second camera (model/position: set `cam_diagonal` once known; the runner works
  with the overhead camera alone). It must see the whole board from a corner direction at 35-55 degrees elevation, with the arm
  at its ready pose not hiding the board. Used by the board measurement (two views recover the board height, issue #35).
- **Wrist camera:** the official Hex-Nut 32x32 UVC mount (printed; `wrist_camera_mount` in the print kit), UVC module on
  it. Kripner's fitted rig matches the official hex-nut CAD within 0.6 degrees / 6 mm, so either name is a fine first guess,
  but the hand-eye calibration (section 4.6) replaces both and is mandatory before wrist-guided grasps.
- Lighting: diffuse, no strong shadows or glare on the board. Constant (see the filming guide).

## 3. Software setup (30 min)

```bash
git clone https://github.com/flhkl1/chess-bot.git && cd chess-bot && git checkout ik-real   # until the PR is merged
bash setup/linux_env.sh            # .venv, LeRobot 0.6.1, MuJoCo 3.12, Kripner's code in third_party/vla-chess
source setup/env.sh                # so lerobot calibration files land in calib/lerobot/
export MUJOCO_GL=osmesa            # EGL does not work on this machine
PY=.venv/bin/python
$PY ik_chess/real/run.py selfcheck --allow-nominal-board      # no hardware: units, ready pose, config
$PY -m pytest ik_chess/real/tests -q                           # all hardware-free tests (about 2 min)
```
Config file: `calib/ik_real.json` (see `ik_chess/real/ik_real.example.json`; every key has a safe default). Unknown keys
are an error. Typical keys to set: `port`, `cam_overhead`, `cam_diagonal`, `cam_wrist`, `robot_color`, `setup`.

## 4. Calibration (3-4 h, in this order; redo what the table at the end says)

### 4.1 Arm joint calibration (LeRobot) - 15 min
```bash
lerobot-find-port                  # unplug/replug to see which /dev/ttyACM* is the follower
lerobot-calibrate --robot.type=so101_follower --robot.port=/dev/ttyACM0 --robot.id=follower
```
Hold the middle pose from the LeRobot SO-101 docs EXACTLY (README section 4a). Redo this whenever a servo is
re-seated. The extended links change the geometry but not the zero pose.

### 4.2 Camera lenses (ChArUco intrinsics), per camera - 20 min each
Print `calib/charuco_7x5_30mm_letter.pdf` (or `_a4`) at 100 %, check the 100 mm ruler, tape flat on something rigid.
```bash
$PY src/robot/calib_charuco.py capture --source 0 --out calib/photos/overhead      # Space = save, q = quit; 20-25 photos
$PY src/robot/calib_charuco.py calibrate "calib/photos/overhead/*.jpg" --square_mm 30 --camera overhead --out calib/camera_intrinsics_overhead.json
```
Same for the diagonal camera (`--source <its index>`, photos in `calib/photos/diagonal`): its `--camera` flag only accepts
`overhead` or `wrist`, so leave `--camera` out and write `--out calib/camera_intrinsics_diagonal.json`; the board measurement
(section 5.1) takes K and the distortion from the calibration result. The wrist camera is the same with `--source 2` and
`--camera wrist` (`calib/camera_intrinsics_wrist.json` already exists from Kripner's camera: recalibrate if yours differs).
Accept RMS below
0.7 px (aim 0.5). Cover the frame edges and corners.

### 4.3 Camera extrinsics (T_robot<-camera) - 40 min
Follow `docs/board_geometry.md` section A.3 exactly: lay the ChArUco sheet flat on the table where both cameras see it,
photograph with each camera (arm out of view), jog the gripper tip onto >= 4 ChArUco inner corners and record the arm FK
for each, `rigid_fit`, then `camera_pose_from_points` per camera (RMS < 1 px). Save a camera as JSON in `board_geometry.Camera`
form (`{"name","K","dist","T_rc","sigma_px"}`) to `calib/extrinsics_overhead.json` (a list of cameras is also accepted).
To read the arm FK for those touches without a board model, use the free-drive tool (the arm goes LIMP, support it; type
`FREE DRIVE`): `$PY ik_chess/real/run.py fk --out calib/touches.csv`. Move the closed jaw tip onto a ChArUco corner by hand, type
the corner id, Enter: the tip position (mm, robot frame, the EXTENDED twin's FK) is appended to the CSV. Use this FK, not the
stock-URDF tools, so that extrinsics, touch checks and planning share one frame.
Redo whenever a camera or the arm base is touched.

### 4.4 Joint offsets: the hover check (issue #8) - 30 min
The sim kinematics use the model zero; the real servos have per-joint offsets. Measure them with the hover test (7.3 below):
if the closed jaw is consistently displaced from the square centres, put per-joint offsets (degrees, Kripner's units) in
`calib/joint_residual_deg.json`, e.g. `{"shoulder_pan": 1.5, "wrist_flex": -2.0}` (README section 4c). Re-run the hover test
until the largest deviation is below 3 mm. Do not skip: the FK-only projection of the wrist camera was found to be off by
about a square without this (issue #21).

### 4.5 Board model and the touch check -> section 5.

### 4.6 Wrist camera hand-eye calibration (MANDATORY before wrist-guided grasps) - 40 min
1. Put the ChArUco sheet FIXED flat on the table in reach of the wrist camera (tape all four edges).
2. Capture (arm goes LIMP, you move it by hand; type `FREE DRIVE` to confirm; support the arm):
   ```bash
   $PY ik_chess/real/run.py handeye-capture --board-model calib/board_model.json --out calib/wrist_handeye_samples
   ```
   A live window shows how many corners the wrist camera sees. SPACE saves a view (needs >= 12 corners), q finishes. Save
   15-25 views: vary the height (10-30 cm), tilt the camera every way, and ROLL the wrist. Views that only translate give a bad solution.
3. Solve and verify:
   ```bash
   $PY ik_chess/real/run.py handeye-solve --board-model calib/board_model.json --samples calib/wrist_handeye_samples
   ```
   It runs `cv2.calibrateHandEye`, refines by a bundle adjustment on the pixel error (FK from the EXTENDED twin, not the stock
   URDF), prints the reprojection RMS in px and mm, and writes `overlay_NN.png`: red circles are detected corners, green dots
   the corners predicted from the calibrated mount. ACCEPTED requires RMS below 3 px and 2.5 mm; then `calib/wrist_hand_eye.json` is
   written. If rejected, recapture with more varied poses, or fix the joint offsets (4.4): wrong joint offsets are the usual cause.
4. Set `"wrist_refine": true` in the config only after this passes.
Redo after any change of the wrist mount, camera or gripper.

### 4.7 Touch test - in section 5.

### 4.8 When to redo
| Event | Redo |
|---|---|
| board moved | 5 (board measurement + touch) |
| camera bumped / refocused | 4.2 (if refocused) and 4.3 for that camera, then 5 |
| arm base moved | 4.3, 4.4, 5, 6 |
| servo re-seated or arm re-calibrated | 4.1, 4.4, 4.6 |
| wrist camera or mount changed | 4.2 (wrist), 4.6 |
| any doubt at the start of a day | overlay check (5.2) and rung 3 |

## 5. Board measurement (issue #35) and touch verification - 45 min

### 5.1 Measure the board
Follow `docs/board_geometry.md` section B: both cameras, one snapshot each with the arm out of view, find the four playing-area
corners, run `src/robot/board_geometry.py --cams cams.json --corners corners.json --z <thickness> --thickness <thickness> --out calib/board_model.json`.
**Label a1 correctly: the corners order is a1, h1, h8, a8 and the loader cannot know which side the robot plays.** With the
default robot colour (black) rank 8 must be the edge NEAREST the arm; if you labelled the other way, `selfcheck`/`plan` refuse
with "robot_color=black needs rank 8 nearest the arm". Expected from simulation: corner error 1-1.2 mm with ideal, 2.3-2.9 mm
with good, 4.4-5.4 mm with typical calibration. A square is 30.9 mm, so a 5 mm error is still a grasp but a poor placement.

### 5.2 Overlay
Project the fitted lattice into both images (docs/board_geometry.md section C): lines must sit on the square edges in both views.

### 5.3 Touch verification and refinement (slow, EMPTY board, ~10 min)
The arm hovers 1.5 mm above 3 board corners, you confirm or jog, and the board model is refined (x, y, yaw, height).
```bash
$PY ik_chess/real/run.py touch --execute --slow --board-model calib/board_model.json      # dry run without --execute
```
For each corner (a1, h8, h1 by default) the arm moves above it, then down to 1.5 mm above the surface. LOOK FROM THE SIDE
(or from above): the point to align is where the two closed jaw pads meet (the planner's TCP). Type `x+0.5`, `y-1`, `z-0.5` (mm)
to nudge, Enter when the closed jaw tip is exactly over the corner and a hair above the surface. `skip` skips a corner,
`abort` lifts and ends. After the last corner it prints the shift, the yaw correction, the height correction and the
residual per touch; the fit says CHECK THE TOUCHES if a residual is above 2 mm or the touches imply a scale error above 1 %
(re-touch the outlier). Answer `y` to save: the old file is kept as `board_model.json.bak`. Pass: residuals < 2 mm.
If the correction is larger than a few mm, redo 4.3/5.1 rather than trusting the touch alone: the touch also absorbs
joint-offset error (4.4).

## 6. Teach the clock and the graveyard tray (20 min, slow)
```bash
$PY ik_chess/real/run.py teach --execute --slow --board-model calib/board_model.json
```
For each target (White button, Black button, first and second slot of the right tray, first slot of the left tray) jog the
closed jaw over its centre with `x+1`, `y-2`, `z-1` (mm) commands and press Enter. It then writes `clock_center`,
`button_dx`, `tray_x0`, `tray_y0`, `tray_pitch` into the `setup` of `calib/ik_real.json` and warns about a rotated clock or an
asymmetric tray. Heights are not taught: set `setup.clock_size = [x, y, z]` (metres, your measured clock) by hand, and
`setup.button_travel` (button travel in metres; sim default 0.006). The button is pressed OPEN LOOP: the twin presses to a
modelled depth; confirm physically at rung 7 and tweak the clock height if it does not click.

## 7. Test ladder (3-4 h). Each rung must pass before the next.

Set up: board with the START position (except rungs 3 and 4: empty board), spare queens in tray slot 0, clock reset.
Everything below is `$PY ik_chess/real/run.py ...` from the repo root. Add `--record out/` to any real run to save
camera streams and joint logs.

**Rung 0 - dry run (no hardware, 5 min).**
`... plan --fen "rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR b KQkq - 0 1" --move e7e5 --board-model calib/board_model.json`
prints the planned duration, the number of ticks and grasp checkpoints, or `PLAN FAILED, nothing was moved` with the reason.
Pass: plans OK for e7e5, a capture, castling (e8g8), en passant, promotion. Planning failures here are sim-planner issues:
report them on #28, do not proceed with that move type.

**Rung 1 - read-only check of the arm (5 min).** `selfcheck` (units round trip) and the unit tests. Then power the arm,
hand on the switch, `... hover-test --squares e4 --slow` WITHOUT `--execute` (plan only).

**Rung 2 - hover over the centre squares, pieces on the board (10 min).**
`... hover-test --squares d4,e4,d5,e5 --slow --execute`. The arm goes to the ready pose and then hovers the closed jaw 92 mm
above each square (high enough to clear a king) and never descends or changes the gripper (the safety layer enforces a
height floor and a locked gripper in this mode). Pass: the jaw is centred over each square within 5 mm.

**Rung 3 - hover over all 64 squares (15 min).** Same board, `... hover-test --slow --execute --serpentine`. Note any square
where the jaw is off by more than 5 mm: a pattern (error growing with distance, or at the board edge) points at the board model
(5), the joint offsets (4.4) or the arm base position.

**Rung 4 - low hover on an EMPTY board (15 min).** `... hover-test --slow --execute --empty-board --height 0.025` then at
`--height 0.015`. The jaw tip now hangs 9 mm / 0 mm above the board. Pass: centred within 2 mm at the centre squares, 3 mm at
the corners. This is the placement accuracy you can hope for.

**Rung 5 - hover a single move (5 min).** `... move --hover --slow --execute --fen <start with e2e4 played> --move e7e5`:
hovers over e7 then e5. Check both.

**Rung 6 - one pawn move, slow, full (20 min).** `... move --execute --slow --fen <...> --move e7e5`. Slow mode is 4x time:
a typical move takes about 80 s. Hand on the switch. The e-stop is Space. Watch the grasp: the jaw closes on the pawn; the
code reads the real jaw angle and aborts (arm holds) if it closed on nothing. Repeat for a pawn on every file and for the
other piece types (rook, knight, bishop, queen, king: issue #6). Log per piece type: grasp success, placement error.

**Rung 7 - capture, castling, en passant, promotion, clock (40 min).** Slow, `--execute`: a capture (the victim goes to the
tray), `e8g8` castling (king first, then rook), an en passant, a promotion (pawn to the tray, spare queen onto the square), and
the clock press. The clock press is open loop: confirm the button clicks, adjust `setup.clock_size[2]` if not.

**Rung 8 - several moves at normal speed (20 min).** Drop `--slow`. Same moves; the overhead verification should say
"board matches" after each.

**Rung 9 - a full game (30 min).**
`... game --execute --engine stockfish --record out/` (or `--engine keyboard` to type the robot's moves). Flow: you move and
press your clock; press Enter in the terminal when your hand is away; the camera suggests your move (Enter confirms, or type the
move); the robot replies, presses its clock and verifies the board. On a mismatch it stops (`STOP: the board does not match`)
instead of continuing on a wrong position: fix the pieces by hand and restart from the FEN with `--fen`.

## 8. Wrist-guided refinement (optional, after 4.6 passes)
Set `"wrist_refine": true` (full mode only). Before a grasp the arm hovers over each square it will pick from (source, victim, castling rook), takes an undistorted
wrist frame, and `Session.wrist_offsets` passes the located piece positions to the planner. Before this, the arm can hover over the source square, take a wrist frame, locate the piece
silhouette and correct the grasp point (`real/refine.py`: classical contrast segmentation with the calibrated camera pose;
it rejects rather than guesses when contrast is low, e.g. a white piece on a light square, or the offset is over 0.4 square).
Measure whether it helps: compare placement error with and without it on 10 moves before turning it on for the game. Placement
is not wrist-refined: it relies on the board model, so the touch test (5.3) matters.

### 8.5 Piece recogniser for the human's move (overhead camera)
The multiset DINOv2 ViT-S of `src/pieces` reads all 64 squares in ONE forward pass (corners come from `board_model.json` and the
overhead extrinsics, so no board detector runs), the calibrated probabilities of the wrist-probe study (`results/pieces/probe/calib.json`,
PR #25) turn the logits into 13-class posteriors, and the rules layer scores every legal move by the log-likelihood of the frame
(`perception.score_moves`; a margin below 3 nats flags uncertainty). Squares whose probability of the expected content is below
`uncertain_thr` (0.85) trigger WRIST LOOKS (needs the hand-eye calibration, `wrist_refine: true`): the arm hovers over the square and the
wrist camera decides occupied / empty; this is folded into the posterior and the move re-scored. The wrist look measures occupancy only
(a wrist-camera type classifier is not available: its accuracy is unmeasured, PR #25); a type doubt is settled by you at the keyboard.
- **CPU (default).** `PieceRecogniser.from_config`; needs the checkpoint `results/pieces/multiset/cls/vits_upright/squares.pt` (not in git:
  `IK_PIECE_CKPT=/path` or `recogniser.ckpt` in the config). Measured on this machine (4 CPU threads, real Fenit photos, `pytest ik_chess/real/tests/test_recogniser.py -s`):
  4.2 s per frame (not the 1-2 s hoped for; your laptop will differ), 98.4 % of squares right on 3 frames, and the rules layer read 4 of 4 real moves
  from real frame pairs with margins of 14-18 nats. Chess is slow enough for that; the runner waits for the board to be still first.
- **Long-lived server, optional (GPU through dibs).** `dibs submit --cpus 4 --mem 8G --vram 3G --time 4h -- python ik_chess/real/piece_server.py --device cuda --port 8765`
  then `"recogniser": {"remote": "http://127.0.0.1:8765"}` in `calib/ik_real.json`. The server binds to 127.0.0.1 only. A CPU server needs no dibs
  GPU but should still be queued if it runs for long (`--device cpu`).
- If the model or checkpoint cannot be loaded the runner prints why and falls back to image differencing + keyboard. `--no-recogniser` forces the fallback.
- Calibrate per camera: the shipped calibration comes from public photos and the Fenit set (the robot's overhead view at about 66 degrees is the weakest regime);
  check on the first game that confidences are plausible and use the keyboard confirmation (default) until you trust it.

## 9. Safety summary
- Dry run by default; `--execute`/`--hover` plus typed confirmation required.
- Planner speeds above the 1.6 rad/s cap are run slower (time dilation, path unchanged); large per-tick steps are subdivided. A plan that still violates a limit is rejected whole.
- Joint limits = model range intersected with your arm's LeRobot calibration range, minus 1 deg; speed cap 1.6 rad/s x time scale;
  per-tick step cap 3 deg; LeRobot's own `max_relative_target` 6 deg as a second layer.
- Workspace box for the tip (config `workspace_xy_m`, `workspace_z_m`).
- `--slow` is time x4 (<= 25 % speed). Hover mode: height floor + locked gripper. Touch jogs: 5 mm per command, never below 0.5 mm above the surface; teach jogs: 5 mm per command, never below the table (needs a clear surrounding: it has no collision check). Timeouts: segment 90 s, move 600 s.
- Tracking error above 10 deg for 0.6 s aborts (blocked arm, collision, lost torque). Segment timeout 90 s, move timeout 600 s.
- Gripper torque is limited by LeRobot (`Max_Torque_Limit` 500, `Protection_Current` 250 on the gripper motor): a 30 kg.cm servo
  will not crush a piece, but it can pinch a finger.
- Abort = hold the present pose, torque stays ON (we construct LeRobot with `disable_torque_on_disconnect=False`; its default
  would drop the arm on every exit). At the end of a command the runner moves back to the ready pose and ASKS before releasing
  torque ("support the arm"); after an abort it never releases on its own. An e-stop pressed while the planner is thinking is
  honoured (it aborts before the first command). Power switch = the real e-stop.
- Every real run is recorded (default `runs/<time>/`, or `--record DIR`): `joints.jsonl` (command vs measured per tick), `events.jsonl`, one mp4 per camera. Recording stops by itself if
  free disk space falls below 2 GB.

## 10. Troubleshooting
| Symptom | Likely cause and fix |
|---|---|
| `PLAN FAILED: carry: no clear transport path` / `plan_grasp` | sim planner cannot find a collision-free path with this layout: try the stock-arm twin to see if it is layout related; report on #28 |
| `trajectory rejected, nothing was moved: joint N out of limits` | pose outside your calibrated range: re-run `lerobot-calibrate` with the full sweep, or move the board closer |
| `trajectory rejected: TCP ... outside the workspace box` | widen `workspace_xy_m` only if the arm really can go there; otherwise the board model or layout is wrong |
| `start pose is X deg from the arm` | the arm was moved after the last command: go to the ready pose first (`hover-test --squares e4`) |
| `tracking error ... deg` | arm blocked by a piece/cable, or the supply sags: check power, lower speed, clear the path |
| `closed on nothing (miss)` | the piece was not where the planner thought: check 5.3 and 4.4; with wrist refine on, check 4.6; re-seat the piece |
| jaw consistently off the squares | joint offsets (4.4) or board model (5); a pattern vs distance suggests a scale/yaw error |
| `robot_color=black needs rank 8 nearest the arm` | a1 labelled on the wrong corner, or the arm is on White's side: set `robot_color` |
| overhead verification says MISMATCH | a piece was knocked or left unplaced; the runner stops, fix by hand, restart from the FEN |
| camera suggests the wrong human move | light change or hand still in view; lighting must be constant; just type the move |
| jerky motion | USB serial latency: use a short good cable, direct port, close other programs; the replay waits for the arm each tick |
| the camera frame is stale | unplug/replug, check `cam_*` indices (`ls /dev/video*`: the first of each pair) |

## 11. Making the demo video
See `docs/DEMO_VIDEO.md` (camera angles, lighting, shot list, what to record, how to use the recorder).
