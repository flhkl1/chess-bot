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
- Facing forward, the long arm cannot fold off the board with this floor: the **parking pose is rotated 90 deg to the side** (pan -90).

## The IK player on the long arm (`scripts/long_arm/ik.sh`, `calib/ik_real_long.json`)
Config: arm `long` (+140/+150; `extended` is +50/+50), id `so101_long_follower`, measured board + residuals, lift floor -7 deg
(planner frame), parking pose `[-90, -4, 72, -75, 0, 17]`, per-joint speed caps 12/12/12/25/40 deg/s, workspace x +-0.40 m, typed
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
