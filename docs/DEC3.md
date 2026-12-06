# 2026-12-03: the long follower on Jack's home rig (what we did, what broke, what we learned)

Branch `jack/long-arm-bringup` (worktree `~/Desktop/chess/chess-bot-long-arm`), tracked under #400 / #407. The lab-notebook
entries are in `docs/LOG.md` (2026-12-03 evening); this page is the summary to read first. Numbers are measured on the real arm unless
marked "sim".

## The rig today
- **Arm:** Jack's stock follower `New`, converted onto the printed long links (+140 mm upper arm, +150 mm forearm, PLA prototype) with
  the 70 mm shoulder spring (CREEYA 1.2 x 12 x 70, measured 2026-12-02: 0.335 N/mm, 3.1 N initial tension, pull starts at 73.8 mm pin
  distance; `src/robot/arms/spring_measured.json`). Same six 12 V STS3215 and board (`...5B91027328`). Leader: the stock SO-101 (`...5B90151704`).
- **Base flat on the table** (the riser pads of the stock setup were removed), clamped; **T11 base clamp test passed** (operator report).
- **Board:** the small folding board (27.25 mm squares), robot plays Black (rank 8 nearest the arm), placed so rank 8's near edge is
  **~263 mm from the pan axis** (measured by the touch fit below).
- **Cameras:** C920 overhead, Sonix side, global-shutter wrist camera (its USB cable is too short for the long arm's reach: unplugged
  during arm work; needs a 1-2 m extension).

## Calibration
1. **LeRobot calibration in LeLab** (17:55). LeLab names the calibration file after the LeLab robot, so it was saved as `New.json`;
   copied byte for byte to `calib/lerobot/robots/so_follower/so101_long_follower.json`. The leader kept its 2026-11-09 calibration
   (id `New`). LeLab shows a joint "green" only for a stock SO-101's full range; the long arm's shoulder never turns green, and Save
   Calibration (orange) still saves.
2. **The spring limits the shoulder backwards:** below about -20 deg (servo reading) the spring bows sideways and pops; the design
   assumed it goes slack down to the post at -60. Model pin distances: 87 mm at 0 deg, 67 mm at -20, 54 mm at -45: once the pins come
   closer than Lp minus the hook play, the spring must bow. Evidence for Lp ~73.8 mm rather than 62.6 (#408).
   **Operating floor: servo -17 deg** (teleop clip `--lift-limits -17 75`; IK planner floor -7 deg in the corrected frame, below).
3. **Hand-held middle pose was ~10 deg off:** the touch fit gave joint residuals shoulder_lift **+9.88**, elbow_flex **-8.53**,
   wrist_flex **+11.75** deg (`calib/joint_residual_long.json`). Without them the FK tip read 17-50 mm too high on the board.
4. **Board + residuals from teleop touches** (`scripts/long_arm/teleop.sh touch` -> `long_probe stills --cams ''` ->
   `scripts/long_arm/fit_board_touches.py`): 4 playing-area corners + 6 square centres, flat-board prior, board top prior 16.8 mm.
   rms 5.4 mm, leave-one-out median **7.5 mm** (`calib/board_model_long.json`).

## Teleop (stock leader -> long follower)
- **LeLab's teleop is wrong for this arm:** it copies normalized degrees, so the follower was off by shoulder 20.5, wrist_flex 7.7,
  elbow 7.0, roll 6.5, pan 4.6 deg, with no step limit and the stock limits written into the servos. That was the "janky" teleop.
- **`teleop_long.py` fixes the offsets** (mid-range offset per joint), clips the shoulder to [-17, +75], caps each step (8 deg), 30 fps.
  Polling is not the bottleneck: leader read 1.5 ms median / 2.2 ms max, 29.9 Hz achieved.
- **Ready pose = the folded rest** (shoulder on the spring post, servo -63 deg, below the -17 floor). `--ramp-start-s 6` raises the
  follower slowly to the leader's clipped pose before teleop or recording starts (sim-checked, mock-tested, works on the arm).
- The clip messages used to say "bring the leader back", which read like a hang: now they say what is happening, with a 15 s countdown.
- **Dead zone:** with the -17 floor and the 20.5 deg shoulder offset the leader's upper arm has to come up to about vertical before the
  follower's shoulder moves at all.
- One-word stages: `scripts/long_arm/teleop.sh dry|check|live|touch`.

## Reach (sim, then confirmed with the measured board)
- With the shoulder held at >= -17 deg the long arm cannot reach rank 8 at the old stock placement (~100 mm): 30 squares out at the
  grasp height, 40 at the 92 mm hover (base on the table). At **260 mm** everything is reachable. With the measured board and the
  real floor, only b8-e8 are out at the 92 mm hover (all 64 reachable at grasp height).
- The parking pose faces FORWARD (`[0, -4, 72, -90, 0, 17]`, the operator's rule since late November; an earlier draft of this page had it
  rotated 90 deg to the side, which was wrong).

## The IK player on the long arm (`scripts/long_arm/ik.sh`, `calib/ik_real_long.json`)
Config: arm `long` (+140/+150; `extended` is +50/+50), id `so101_long_follower`, measured board + residuals, lift floor -7 deg
(planner frame), parking pose `[0, -4, 72, -90, 0, 17]` (forward), per-joint speed caps 25/20/20/40/60 deg/s, 60 Hz command rate, workspace x +-0.40 m, typed
confirmation off (operator request), cross-track and pacing off, stall guard 40 mm (like the stock rig).

What happened on the first real runs, in order (runs/20261203_19xxxx-20xxxx):
| run | what stopped it | cause | fix |
|---|---|---|---|
| hover with `--hover` | nothing moved | `hover-test`'s real flag is `--execute` (it maps it to hover mode) | launcher docs |
| 195242 | cross-track 13 mm at t=0 | the arm started below the lift floor; the replay's droop trim clipped the held start pose to the floor: a 15 deg step | trim never clips a sample outside the limits (b75af5ad, test) |
| 195630 | cross-track 10.4 mm | the long elbow sags ~2 deg behind its command at x0.25 | guards |
| 195925 | cross-track 30.4 mm | pan swung at ~35 deg/s and lagged 3.2 deg, elbow 3.7 | per-joint speed caps |
| 200112 | cross-track 40.6 mm | the parking pose's elbow (85) was beyond the elbow's calibrated range (78.2 in the corrected frame): the servo stopped at its limit | parking elbow 72; the runner refuses an unreachable parking pose |
| 2007xx | rejected, nothing moved | the sideways parking pose puts the TCP at x -0.30, the box edge | workspace x +-0.40 |
| 200718 | cross-track 40 mm | elbow lag 5.6 deg while lifting the long forearm against gravity (load 3 -> 25 %) | cross-track off like the stock rig; next: sag compensation / higher P on lift + elbow (#141) |
| 200940 | tracking abort, elbow 10.8 deg | go-home (68 deg pan swing) ran clean, all joints within 2 deg. Leave-home to the ready pose stretches the forearm horizontally: the elbow stuck at +5.3 deg (asked -5.5) at ~29 % load. LeRobot caps every goal at 6 deg from the present position, and 6 deg at P 16 is only ~31.6 % torque while the long elbow needs ~36.6 % over board poses (#141, `docs/REAL_CHECK_GAINS.md`): the arm cannot hold its forearm out | P 32 / D 64 on shoulder_lift + elbow_flex with `ik_chess/real/set_gains.py` (arm limp + resting; a limp LeRobot connect writes 16 / 32 back) |

Learnings:
- **Dry runs do not apply the servo range** (no driver, no `hw_limits`): a pose outside the calibrated range only shows on the arm.
- **The long arm lags and sags several degrees at P 16** (elbow 2-6 deg, pan 3 deg at 35 deg/s): at 0.5 m that is 20-50 mm at the
  TCP. The team's model predicted ~7 deg at the worst board poses (#138, #141). Fixes in order: per-joint speed caps (done), sag
  feed-forward fitted on still holds (the fit on moving runs was poor), P 32 / D 64 on shoulder and elbow (`ik_chess/real/set_gains.py`).
- **P 16 cannot hold the long forearm out:** with LeRobot's 6 deg lead cap the servo never sees more than 6 deg of error, ~31.6 % of stall at P 16;
  the long elbow needs more (the team's model said so before the arm existed: #138 / #141). Not a collision, not a calibration error.
- **The sag model's torque leaves out the shoulder spring** (`SagModel` uses MuJoCo `qfrc_bias`; the spring is a passive force):
  `scripts/long_arm/fit_sag.py` fits with the holding torque (gravity minus passive).

## Planned tests
- **Wrist camera as a probe for uncertain pieces:** when the overhead/side read of a position is unsure about a square, look at it with
  the wrist camera to settle it (runner: `uncertain_thr`, `max_wrist_looks`, `relocate`; long-arm procedure and scorer: PR #402,
  `docs/REAL_CHECK_WRIST_PROBE_LONG.md`). Needs the wrist camera's longer cable and its hand-eye on the long arm.
- Overhead camera pose from one photo of the empty board (PnP on the board grid in the touch-fitted frame), then games with camera reading.
- Piece-recognition data: `src/pieces/capture/capture_server.py` (live view of the three cameras, Collect = one frame per camera per
  second, Finish = zip).

## Evening: the wrist camera, the fixed cameras, and setting the board up from the table

The operator laid all 32 pieces on the table beside the board (two groups, h-file side and a-file side) and asked the arm to set the start
position up itself, then replay famous games. Everything below ran on the real arm unless marked dry.

**Board check with the wrist camera** (`run.py wrist-board`, runs 203735 / 204318): the wrist camera looks at the board lattice from a hover
over six squares; colour-pattern alignment (search +-15 mm: a diagonal one-square shift keeps the colours, so +-30 mm matched that alias) +
sub-pixel corners. Correction applied to the board model: (-4.3, -9.6 mm, -0.1 deg); after it every square reads within ~5 mm.

**Fixed cameras re-posed** (`scripts/long_arm/pose_fixed_cams.py`, `calib/extrinsics_long.json`): the 2026-11-21 poses were stale (base and board
moved). PnP on the board model's 49 inner corners from one photo of the empty board: side 1.11 px over 49 corners (colours 36/36); the parked
arm hides part of the board from the overhead, so a partial grid is placed by trying every numbering, growing each fit, and breaking the 180 deg
tie with the previous pose: 0.88 px over 32 corners. Check: piece positions from the overhead project onto the right pieces in the side view.

**The planner learns the table** (`Layout.table_top`, `setup.table_top` 1.8 mm): off the board slab the surface is the bare table, ~17 mm below
the board top; tray slots stand on it and the sim builds no tray platforms (`None` keeps every other config as it was).
`run.py table-place` / `Session.place_from_table`: hover over the piece, re-centre with the wrist camera (`hover_piece` on the table plane,
looks averaged), pick, place on the square. `run.py setup-board` (`ik_chess/real/setup_board.py`): a resumable inventory, start squares by
type (Hungarian), least crowded piece first, a camera check after every piece; `--survey` hovers and keeps wrist photos to read types.

**Perception on this rig:** the YOLO piece detector finds nothing (0 boxes on overhead / side / wrist views of 32 pieces in the evening light).
Positions came from the overhead (hand-marked bases, then corrected by the wrist camera), types from wrist photos + side-camera heights
(`--survey`, run 214506: the black king's cross, the queen's height in the side view; rooks = wide head, bishops = narrow head + ball).
The fixed cameras' table-position error is shared by a group: ONE shift of (-2.5, +8.7) mm put every piece of the a-file group on its wrist
image, (-7.7, 0) mm for the h-file group; the wrist look of a target is carried to its group (`table_group_m` 150 mm).
`ik_chess/real/table_pieces.py` (background subtraction against `calib/empty_table/overhead.jpg`, the overhead at 20:37 before the pieces were
laid out) finds the pieces but merges touching ones; not used for picks yet.

**The first table picks, what broke and what changed:**
| run | piece | what happened | fix |
|---|---|---|---|
| 211754 | black pawn -> a7 | nothing picked, log said OK: the plan narrows the jaw at the HOVER (13 -> 5.6 deg); the gripper (P16 + friction) stopped at 8.1; the replay took that for contact and held the jaw there through the whole pick; the grasp check passed because the jaw had "closed" since the hover | contact test and the close reference only in the grasp's descent / close phases (86c46067, tests) |
| 212926 | black pawn -> a7 | the jaw closed on a NEIGHBOUR's head (white pawn 8 mm closer than the hand-marked position) at 2.7 deg; "holding", nothing lifted | the wrist look's correction carried to the group |
| 215327 | white queen -> d1 | gripped 3.7 mm above the plan (the left side runs 4-7 mm high: tracking, not FK), at +6.7 deg (the twin's hold -5.2); she slipped out on the lift. The plan's release (5.8 deg) would not have opened a jaw holding at 6.1 | release opens past the REAL contact (7a4570b1, test); table picks: fixed-pad stand-off 5 mm, opening +15 mm (tolerance 2.5 mm vs 1.7) |

**Learnings:**
- A grasp check that only looks at the jaw angle cannot tell a jaw stopped by friction, a neighbour's head or the piece: two of three
  "holding" verdicts were false. Next: confirm with the cameras (the source spot empties, the piece appears between the jaws in the wrist view).
- The real gripper holds a piece at a different angle than the twin predicts (+11.9 deg on the queen today); anything sized from the twin's
  angles (release opening, squeeze) must be measured from the real contact.
- The left (h-file) side runs 4-7 mm higher than commanded at the hover / grasp; the right side < 1 mm: refit the sag feed-forward per side.
- Hand-marked positions from the overhead are biased ~8 mm (the visible base edge is not the centre); one wrist look per group fixes it.

**Games:** `ik_chess/games/world_championships.jsonl` (`scripts/long_arm/games_index.py`): the 1886-2024 World Championship matches from
pgnmentor.com, 1041 games, 89 872 plies, 18 220 captures, 1 820 castles, 53 en passant, 46 promotions, up to 30 pieces off the board at once.

**Videos and logs** of every camera run: release `data-20261203` (one montage per run: overhead, side, wrist + plan / tracking-error panel).

## Night 12-03/04: heights, places, the table clutter

**State at 03:00:** 4 of 32 on the board, all placed by the arm from the table: black pawns f7, g7, black rook a8, and the white bishop on
f2 (aimed at f1, see below).

**Height model, measured with a touch-off probe** (`run.py probe --spots e6,d4,x:y`). The closed jaws go straight down in 1 mm steps (absolute
targets, feed-forward on) until the command-minus-measured gap grows. The arm follows in stick-slip, so a still step is not contact.
- Board (b6, g5, e6, d4, jaws vertical): the jaw met the board with the TCP +1.75 mm (-0.4 .. +4.1) over the board model. The SO-101
  model's fingertips are 6.3 mm below its TCP, so the real jaws end ~4.5 mm higher than modelled.
  - Fix: `setup.jaw_shift` 0.0045 moves the twin's jaws and TCP up the gripper axis. The camera mount hangs on the gripper body and stays.
  - Picks and places don't care whether the error is in the jaws or in the surfaces: both shift together.
  - Lowering the grasp heights instead (tried) sized the jaw for the wrong width: closed on nothing.
- Table: no contact down to TCP 4.5 mm at (-287, 389), where the twin's board-parallel table stood at 8.2 mm.
  - The table is level in the arm frame; the board tilts 1.4 deg.
  - Fix: `setup.table_level` (top_at, tray slots, the sim's floor plane, the wrist looks' table height). Left-side grasps were 6 mm high.
- The kinematic fit (23:11) put the touching jaw end 4.6 mm ABOVE the TCP via its free tool length. That parameter trades against the mount
  translation; the fit cannot separate them. `fit_kinematics.py --dtool-mm` pins it.

**Places stood 4-6 mm above their plan** (runs 220351, 222217, 225338: no trim runs at a place), so pieces dropped when the jaw opened. The
f1 bishop landed half a square off, on the f2/f3 line.
- Fix: `place_trim`. The replayer holds at the last place tick until the trim has the arm on the plan (6 mm downward cap; the load guard
  freezes it on contact) and keeps the correction through the release. Two replay tests.
- The sag feed-forward refit on `sent - measured` (it used `plan - measured`) explains almost nothing (R2 0.03): gains unchanged.

**Table picks, what broke:**

| runs | what happened | fix |
|---|---|---|
| 013555 | the black-piece locator took the arm's shadow (L 40-52), then the black tape (L 25-33), for a black pawn (L 11-21) | dark = L < 40; a blob must be piece-sized (0.15-2.5x the projected silhouette) and not cut by the window edge |
| 014118 | a pawn held ~22 mm up a 28 mm pawn fell out in the carry | the jaw shift above |
| 015047, 022306 | the moving jaw pushes the target into a piece lying beside it (earlier knock-overs; wrist.mp4 t 216-219, 283-288) | none in software: the table needs clearing; asked Jack |
| all | a miss ended the run | a miss opens the jaw, goes home and goes on with the next piece |
| 014453 | a second run opened the servo port mid-move; both died | `ik.sh` holds a lock while a run drives the arm or opens the cameras |

**Board moves:**
- Planned from the folded parking pose, the approach swung the wrist roll to +160 deg on its way to a -120 deg grasp (280 deg range; the cable
  guard refused it). `robot_move` now starts from the ready pose: 100 deg.
- A blind board pick (the f2 bishop, 13 mm off its square's centre) misses. The board grasp (fixed pad first) tolerates ~2 mm.
- The wrist locators cannot segment a piece on the checkerboard yet:
  - background subtraction: the window holds both square colours;
  - two looks warped through the board plane: the registration left whole squares misaligned;
  - a colour mode: the cream pieces are yellower than the white squares (b* +20..24 vs +12..13), the black pieces bluer than the black
    squares (b* -19 vs -3); it worked on one look of three.
- Work in progress: `run.py board-look`, `refine.locate_piece_two_view`, `locate_piece_colour(board=True)`.

**Games:** `run.py replay --game N [--from-ply K] [--max-plies M]` plays a recorded game with the robot on both sides. Dry run: Kasparov-Short
1993 #1, plies 0-5 plan OK (10-24 s of planning each).

## 12-05: a game against a human, rebuilt on the fast mover

**Goal (Jack):** the arm plays a full game against a person on this board as it stands, smooth, 10 s per robot move from the hand-over
(Enter) to the arm at rest. The table work is dropped.

**`ik_chess/real/match/`:** the loop (`loop.py`) is written against four roles (`contracts.py`):
- Engine: Stockfish, 0.5 s.
- Eyes: the overhead YOLO reader, read with the arm at rest.
- Hands: `FastHands`, one fastmove plan per move from the rest pose back to it, run through `Session.execute` with every safety layer.
- Human: the terminal; Enter is the clock.

The supporting files:
- `referee.py`: pure chess. It works out the human's move from a read, checks the board, and keeps the robot's tray order.
- `fakes.py`: the test doubles.

The rules: a missed pick is backed out of (open, up, rest) and retried once from a fresh read; after that the human makes the move.
`run.py match [--script-game N]` plays it; `test_match.py` has 22 tests.

**Findings:**
- **The parking pose hid 41 of the 64 squares from the overhead camera.** The ready pose with the wrist roll at 0 hides none from
  either camera (twin, 25 mm margin), so that is the rest pose. A roll of +45 would hide b1 and c1.
- **The table's absolute +-95 deg roll window left b8 and f8 of the start position with no grasp at all.** Their roomiest grasp
  needs a roll of +125..+150. The real limit is the wrist camera cable: 180 deg of roll per plan, which the safety layer enforces. The
  fast mover now keeps each plan's rolls within 170 deg, including the start and the rest pose.
- **Inverse kinematics was 75 % of the planning time** (991 solves for 1...e5). The grasp IK of every square, piece type, heading and
  tilt is now solved once: `scripts/long_arm/fast_warm.py`, 11 processes, ~8 min, 221 184 entries, keyed to the config.
- **Search order:** jaw headings go in order of the room the neighbours leave, and tilts in order of the square's distance from the
  base (rank 8 reaches only -8..-24 deg).
- **Clearance checks** use conservative advancement (#439): no tick within reach of a piece goes unchecked.
- **Cameras:** the exposure lock from 11-21 clipped the white squares in daylight. Re-locked: overhead gain 127 -> 55. Every square
  the arm did not hide then read correctly.

**Dry run, game 0 with the robot as Black through the match loop:**
- 39 of 39 moves planned, none over the cap.
- Plan median 0.41 s (max 2.0).
- Plan + motion median 5.9 s, max 9.7 s.

**Next:**
- **Pawn tour** (`run.py tour --execute`): one pawn alone on the board, carried to every square. The overhead camera measures each
  landing, and the errors become the arm's aim (`calib/landing_long.json`). Then `--check` measures what is left; the target is
  <= 2 mm.
- **Then a game against Jack.**
