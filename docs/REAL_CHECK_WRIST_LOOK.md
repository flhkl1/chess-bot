# Real check: the wrist-camera close look on known positions (needs-robot, about 1 hour on the stock arm, refs #21)

> **NOT YET RUN ON HARDWARE.** The capture path below is validated in a dry run (the twin plans every leg, the runner's safety layer validates every leg, replay frames stand in for the cameras) and by unit tests with a fake IO. **`--real` has never moved the arm.** Run the dry steps first, keep a hand on the power switch, and treat the first live position as a test of the path, not of the reader.

Why: the user likes the close look (the arm takes a closer look at squares the overhead read is unsure about). The code exists (`ik_chess/ik_chess/perception/`: probe planner, wrist pose library, capture, reader bridge) and was tested in simulation and on smartphone photo pairs, but **no real close-up wrist frame has ever been read by the reader**. This check puts 3 known positions on the board, lets the arm photograph every square from a fixed set of wrist poses, and then scores "overhead + diagonal" against "plus the close looks a trigger rule would take" on the real frames. It gives the first real numbers: pieces right, boards right, looks per board.

Rig: the Nov 21 **stock** SO-101 follower (`calib/ik_real.json`: `arm: stock`, robot id `New`), small folding board, C920 overhead + Sonix diagonal + Jack's global-shutter wrist camera, hand-eye calibration `calib/wrist_hand_eye.json`. The leader is not used. **This is the stock arm, not the long arm**, so the AGENTS.md rule for `teleop_long.py` does not apply and nothing here uses `lerobot-teleoperate` or `lerobot-record`. The sanctioned path for the stock arm is the IK runner's `Session` (`ik_chess/real/`): the twin plans, `real/safety.py` validates the whole plan, the replayer streams it with tracking, timeout and e-stop guards. `known_capture run --real` builds exactly that session (`real.cli.build(..., execute=True, slow=True)`). **Do not run this on the long arm**: it needs its own check (shoulder spring, `docs/LONG_ARM_JOINT_MARGINS.md`).

## 0. Before you start (once per session, 15 min)
1. The arm has passed rungs 0 to 3 of the test ladder in `ik_chess/docs/REAL_ROBOT.md` section 7 on this rig, the hand-eye (section 4.6) is current, and the board model and touch check (section 5) are current. The wrist poses come from the twin's forward kinematics plus the hand-eye mount, so **a stale hand-eye or board model puts every wrist crop in the wrong place** (the reader pads by 0.25 square; the measured hand-eye error is about 2.8 mm).
2. Read-only checks (nothing moves, torque untouched): `PY=.venv/bin/python; $PY ik_chess/real/run.py selfcheck --hardware` (board, robot colour, units, servo Status / temperature / voltage) and `$PY ik_chess/real/run.py read-board --fen <the first position's FEN>` (cameras only, the arm is never connected: checks the overhead camera sees the board and the reader runs).
3. Lamp fixed and written down (name and lux from a phone app); cameras locked (exposure, white balance); wrist camera focus fixed (autofocus off, focus 750 as calibrated). Nobody moves a camera after this point: **if either fixed camera is bumped, redo the ChArUco extrinsics first** (capture records `calib_version` and the scorer refuses to mix versions).
4. Board clear, spare pieces in a box away from the board (no trays are used), hands and phones out of the frame while the arm moves.
5. The arm at `HOME_Q` (folded upright over its base), put there by hand with the power off, as for every runner command.

## 1. Prepare on the laptop (no hardware; about 20 minutes, through dibs)
Everything in this section opens no serial port and no camera. `$PYTHONPATH` must contain `ik_chess` (the package lives in `ik_chess/ik_chess`).
```
export PYTHONPATH=$PWD/ik_chess MUJOCO_GL=osmesa; PY=.venv/bin/python; D=~/.cache/claude-scratch/wristlook
# 1.1 the wrist pose library for THIS rig and wrist housing (about 10 min, 2 CPUs, about 3 GB): dibs submit --cpus 2 --mem 3G --time 20m -- ...
$PY -m ik_chess.perception.wrist_library --out $D/lib.npz
# 1.2 the fixed coverage set: the same wrist views for every board (13 views on the measured rig, every square seen at least twice at >= 70 px, plus low "profile" views)
$PY -m ik_chess.perception.capture coverage --lib $D/lib.npz --out $D/coverage.npz
# 1.3 the plan: the 3 positions with diagrams, every wrist view (joint targets, range, elevation, squares seen), a time estimate. MOVES NOTHING
$PY -m ik_chess.perception.known_capture plan --coverage $D/coverage.npz --out $D/plan.json
# 1.4 the DRY RUN: replay frames, the twin plans and the safety layer validates every leg, finished board JSONs are written. MOVES NOTHING
$PY -m ik_chess.perception.known_capture run --coverage $D/coverage.npz --out $D/dry --no-prompt
$PY -m ik_chess.perception.capture validate $D/dry
```
Read the output of 1.3 and 1.4: the list of views should start and end at home, every leg must say OK in `plans_validated`, and `timing.robot_s` in each `board_*.json` is what the arm would take. A leg the checker refuses is reported (`LegBlocked`); re-run 1.2 rather than editing anything.

## 2. Positions to set up (the three FENs, `ik_chess/docs/wrist_look/positions.json`)
White at the bottom, **a1 at the robot's a1 corner** (the one `selfcheck` reports for `calib/board_model.json`). The run prints the diagram of each position before it starts. Pieces come from one set only; any extra piece stays in the box.
| name | pieces | what it tests |
|---|---|---|
| `italian_open` | 32 | an ordinary legal middle position, both colours, every type, open diagonals |
| `crowded_mixed` | 30 | both bishops, knights, queens and kings within two squares of each other, a white and a black piece on almost every neighbouring pair: the type and colour mix-ups of the uncertain squares |
| `tall_endgame` | 11 | the tallest pieces (queens, kings, a rook) alone in the open: a close look at a lone tall piece |
Setting up a position takes about 3 to 4 minutes (check it twice: **a wrong setup is read as the reader's error**). Do not nudge a piece after the capture starts.

## 3. Run it live (the stock arm, slow mode, one position at a time)
The live run always uses slow mode (time x 4, at most 25 % speed). The software e-stop is Space, Esc, q or Ctrl-C, or `touch ESTOP` in the directory you ran from; it makes the arm HOLD its pose. The power switch is the real e-stop and cuts torque (the arm FALLS: hold the forearm with the other hand when you use it).
```
$PY -m ik_chess.perception.known_capture run --coverage $D/coverage.npz --out ~/wristlook_real --select italian_open --set stock_plastic --lamp <name> --lux <lux> --real --i-am-at-the-robot
```
Without `--select` it runs the three positions in order and waits for you (Enter) before each one. **Order of the first session: only `italian_open` first; check the printed result and the frames before the other two.** It asks nothing else: `--execute` is the go-ahead on this rig (`confirm_real` is false in `calib/ik_real.json`), it prints the banner with the e-stop keys, records `joints.jsonl`, `events.jsonl` and one mp4 per camera under `runs/<time>/`, and after each position the arm is back at home. **`known_capture` closes the session without releasing torque and without asking** (`Session.close` never cuts torque): the arm keeps holding home. Before you switch the power off, support the arm with your hand (switching off makes it fall); you do not need to run anything to "release".

Each position: the arm leaves home, the fixed cameras are grabbed first (overhead, diagonal), then it visits the wrist views one by one (checked leg, settle 0.7 s, grab), and returns home. **Keep clear until it is home.**

## 4. Safety (the runner's limits apply; this adds the capture-specific ones)
- Planner: the twin is planned with every piece parked away and a worst-case king-height cylinder on every square plus the camera-housing explicit distances (the capture never believes where a piece is); a leg with no collision-checked path is refused and nothing moves.
- Runner (`real/safety.py`): joint limits (calibration range minus 1 degree), speed cap 1.6 rad/s times the slow factor, per-tick step cap 3 degrees, workspace box, tracking error above 10 degrees for 0.6 s aborts, segment timeout 90 s, move timeout 600 s. A plan that violates a limit is rejected whole.
- **Abort rules (stop, hold, do not release torque): ** the arm touches or nudges any piece (note which); any buzz, shake or stall; a leg that stops for more than 20 s; `Present_Temperature` above 55 C on any servo (`selfcheck --hardware` between positions); the board or a camera moves. After an abort the runner never releases torque by itself, and neither does this capture at the end.
- Never connect with the arm held in a pose you do not want it to keep, and never bypass `known_capture` with a bare LeRobot `connect()`.
- The capture never moves a piece (no grasp, no jaw close). The gripper stays as the runner leaves it.

## 5. What gets saved and where
Under `--out` (here `~/wristlook_real/sessions/<session id>/`; the session id is the date and time, `_dry` appended for dry runs):
- `<board_id>/overhead.jpg`, `<board_id>/diagonal.jpg`, `<board_id>/wrist_00.jpg ... wrist_NN.jpg`: the RAW frames (the reader undistorts them itself).
- `board_<board_id>.json`: percep-model's paired-capture format (`src/pieces/reader2/capture_format.py`, validated on write): the 64 labels and FEN you set up (`label_source: human`, `label_checked_by: operator_fen_setup`, `position: <name>`), lamp and lux, and for every view the calibrated pose (camera from board, square units), `calib_version`, and for wrist views range, elevation, the 6 joint angles measured at the grab and the coverage index.
- `runs/<time>/` from the runner: `joints.jsonl` (command vs measured per tick), `events.jsonl`, mp4 per camera. Keep it: it is the evidence for any abort.

## 6. Score it (afterwards, GPU through dibs; about 10 minutes for 3 boards)
The reader weights are not in git: `rclone copy Pathfinder:chess_data/percep_model/20261124/train13_B_full/squares13.pt ~/.cache/claude-scratch/percep-model/train13_B_full/`.
```
dibs submit --cpus 2 --mem 4G --vram 1500M --time 20m -- env PYTHONPATH=$PWD/ik_chess $PY -m ik_chess.perception.score_wristlook --captures ~/wristlook_real --out ~/wristlook_real/score
```
`score_wristlook` reads every view with the trained reader (calibrated), projects the board corners into each undistorted wrist frame from the captured pose (a close view never shows four corners), counts only squares inside the frame with margin (0.25 square) and at least 70 px, and fuses with percep-model's `read_view.fuse`. It writes `wristlook_scores.md` and `.json`: per position and in total, **squares %, pieces right %, boards right %**, for the fixed reading (overhead + diagonal), then with the looks a trigger rule would take (`p<0.9`, `p<0.99`, the 4 or 8 least certain squares: **flags per board and looks per board**, the share of the fixed errors that were flagged), with all wrist views (the upper bound), and one wrist look alone by elevation bin. Parameters are fixed before the first run: tau_fixed 1.0, tau_wrist 0.6 (`@tau1` rows use 1.0), at most 12 looks. Each look is one captured coverage view, so "looks per board" is an upper bound on what a planner choosing its own poses would take.

## Pass / fail (read the result; nothing is tuned on it)
- **The path works:** all three positions finish, no piece moved, every board JSON validates (`capture validate`), the wrist frames show the board squares sharp (look at 3 of them yourself), and the joint state at the grabs matches the plan.
- **The close look helps** if, on the real frames, `p<0.9` or `p<0.99` raises pieces right and boards right over the fixed reading with a number of looks the user accepts (about 2 looks per board is cheap; the benchmark says `p<0.9` flags about 1.7 squares per board and covers about a third of the errors on a hard set, `p<0.99` flags 4.2 and covers 62 percent).
- **It does not help** if wrist-only reading is no better than the fixed reading on the same squares: then the close-up needs its own training data (the reader has never seen real close-up frames), not more looks.

## What the outcome means
- **Wrist-only clearly better than fixed on the same squares (especially low elevation):** the close look is real; next step is the planner choosing its own poses for the flagged squares (`probe_planner.py`) and a trigger threshold.
- **Wrist-only not better, but fusion with `@tau1` hurts and `tau 0.6` is neutral:** the reader misreads close frames; collect and label close-up frames (this session's frames, labelled, are the first of them).
- **Poses wrong (the wrist crops are off-square, the board not where the pose says):** the hand-eye or board model is stale; redo section 4.6 of `REAL_ROBOT.md`; do not read any number from this session.

## Stop conditions (stop, hold the arm, support it, power-cycle if needed, keep `runs/<time>/`)
- Any piece touched or displaced, any buzz or shake, `Present_Temperature` above 55 C, a tracking-error abort, a leg timeout, a camera or the board moved, or an e-stop press you did not intend.
- After a stop do not restart the same position: check the board against the diagram first.

## End of session
The capture ends with the arm at home and torque ON. Support the arm with your hand, then power off. Note the lamp, lux, set and any aborted position in `<out>/NOTES.txt`. Post the `wristlook_scores.md` and the `runs/<time>/summary` on #21.

## Duration
About 1 hour on the stock arm: 15 min checks (section 0), 20 min preparation on the laptop (section 1, run it the day before), then per position about 3 to 4 min setup plus the capture (the arm time of one position at slow speed is printed by the dry run and plan in section 1: the dry run of this rig's coverage set (13 wrist views) validated 45 plans and gives **about 30 s of arm motion and settles per position** at the session's slow scale; add about 1.5 s per frame grab and the camera latency, so budget **about 1 to 2 minutes of arm time per position** and do not wait for it to finish quickly: the first live position is the real timing), plus 10 min scoring afterwards.

## What this check does NOT cover
Choosing its own poses (the capture visits a fixed coverage set), a trigger inside a live game, the long arm, motion near a pawn in a crowded cluster at close range beyond what the checked legs allow, labelled close-up training data, and the board-level calibration of the fused read (that needs the paired captures of `ik_chess/docs/percep_probe/capture_operator_procedure.txt`, which this is the known-position cousin of).
