# Wrist camera-to-arm calibration and the session-start check (#602)

The wrist loop reads pieces and squares through one chain: measured joints -> twin forward kinematics -> `T_gripper_cam` (the camera's mount on
the gripper, `calib/wrist_hand_eye_long.json`) -> pixel. If the mount is off by a few mm or a degree, every wrist read is off by that much. This
makes the calibration a repeatable step: `scripts/long_arm/wrist_calib.py collect | fit | check`.

Status: **offline-tested only** (`ik_chess/real/tests/test_wrist_calib_sim.py`, sim-rendered frames through a known 3 mm / 1.5 deg camera error).
It has not run on the rig. The run times below are estimates (the runner's hover planner takes 8-37 s per hover, #598); measure them at the rig.

## At the rig

All commands from the rig's checkout, `scripts/long_arm/ik_py.sh scripts/long_arm/wrist_calib.py ...`, with `--config calib/ik_real_long.json`.

1. **Dry run first** (`collect` without `--execute`): the twin plans all 48 poses, nothing moves. Check that none are "not reachable".
2. **Collect** (`collect --execute`, EMPTY board, about 15 min): 8 squares (b2 g2 d3 e4 d5 e6 b7 g7) x TCP heights 92 / 130 mm x wrist turns 0 / +90 / -90 deg
   (never 180: the camera cable). The runner's own collision-checked hover and TCP jog, as `overnight/cal_looks.py`. `--execute` is the
   runner's usual go-ahead (hand on the power switch, e-stop keys). Frames and `looks.json` go to `~/wrist_calib_runs/<time>/`; the script refuses a
   folder inside the repo. **Never commit, post or upload those frames: they show the home.**
3. **Fit** (`fit <folder>`, a minute, no arm): finds the lattice corners and prints before / after residuals in mm and px. Fits the camera's
   rotation and translation (6 numbers). It does NOT fit joint offsets or the board model (every hover is vertical, so board height and the mount's
   translation along the gripper axis cannot be told apart). Add `--write` to write `cfg.hand_eye` (default `calib/wrist_hand_eye_long.json`) with
   `date`, `git_sha`, `n_frames`, `n_corners`, `median_mm`, `max_mm`, `median_px`, `max_px` and the per-look medians; the old file is kept as
   `<file>.before_<YYYYmmdd_HHMM>`. Commit the calib file (numbers only), not the frames. The loop reads the same `T_gripper_cam` key as before.
4. **Check** (`check --execute`, about 3 min, start position or the real board): 5 fixed poses over ranks 3-6 (c4, d4, e4, e6, f5, in that order; all at 190 mm TCP height, turns 0 / 0 / +90 / +90 / +90; higher than the collect's 92 / 130 mm so the camera sees at least 12 lattice corners at 42 mm squares),
   no fitting. Prints `PASS` or `FAIL` and exits 0 / 1. `check --frames <folder>` re-judges saved frames without moving.
5. **At the start of every session**: add `--wrist-check warn` to `play` or `match` (`strict` aborts on FAIL). `warn` prints the verdict and goes on.

## What PASS and FAIL mean

The residual of a corner is the distance, on the board plane, between the model's lattice point and where the camera sees it through the calib file.

| rule | limit | why |
|---|---|---|
| median over every corner of the 5 looks | <= 1.0 mm | a grasp must land within 2 mm of the piece center; the wrist read may use half of that, the arm's own control the rest. The by-hand fit of 12-08 read 0.9 mm median. |
| the worst look's own median | <= 2.0 mm | one bad pose is one bad grasp region: no look may use the whole tolerance |
| looks with >= 12 corners | >= 4 of 5 | a wrong calib moves the corners off their predicted pixels and they are DROPPED, not reported large; too few corners is a FAIL |

- **PASS**: the camera chain agrees with the board to well under the grasp tolerance. Go on.
- **FAIL**: do not trust wrist reads. Either the camera mount moved (knocked, re-seated: refit) or the board moved or the joint zero drifted. The check cannot tell these apart.
  Run `collect`, then `fit`; if the fitted median is still over 1 mm, the cause is not the mount (look at the per-look medians: a pattern over squares means joints or board model).
- A pass says nothing about the board model's own accuracy against the pieces, only that camera, joints and board model agree.

The limits are fixed in `wrist_calib.py` (`MEDIAN_MM_MAX`, `LOOK_MEDIAN_MM_MAX`, `MIN_CORNERS`, `MIN_LOOKS`); a change needs a reason on #602.

## Not done

Measured run times; a run on the real arm; hooking Yuan's `play_loop` (`closed-loop-wrist`, only after his OK on #9); a rail version (the poses assume the fixed station).
