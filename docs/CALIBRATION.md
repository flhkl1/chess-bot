# Rig calibration: the standard procedure (long arm, 42 mm board)

One procedure, run the same way after every setup change, with a number and a limit for every check. Written on
2026-12-09 after the fourth setup (Nov 21, Dec 3, Dec 5 / Dec 8, Dec 9) needed improvised calibration and still
failed: after a bump the arm reached about a square off, and the game's wrist loop reported "lattice 0 of N corners".

Code: `ik_chess/real/calibrate.py` (stages, questions, journal), `ik_chess/real/calib_fit.py` (the maths and every
limit, `GATES`), `scripts/long_arm/calibrate.sh` (the launcher), `scripts/long_arm/calib_answer.sh` (answer from another
shell), `scripts/long_arm/calib_loopcheck.py` (the last gate).

## Why it is built this way

1. **Bootstrap with a powered teach, not with a camera.** Every automatic tool (`wrist-board`, the game's wrist loop,
   `white_balance.py`, `pose_fixed_cams.py`) only works when the board model is already within about half a square
   (about 2 cm on the 42 mm board). After a bump nothing gets them there. A person (or an agent looking at the saved
   wrist photos) can always say "the jaw is over the wrong square, move it toward the h-file".
2. **Teach with the arm powered.** On Dec 5 the board was taught with the arm limp (hand-guided). Powered moves then
   landed about 17 mm off and about 30 mm high (the Dec 7 "ruler correction"). The planner commands a powered arm, so
   the teach records the commanded TCP while the arm holds the jaw over each square centre. It also logs the
   measured-joint TCP, so the gap stays visible.
3. **Teach on empty squares, with the pieces on the board.** The procedure chooses 4 spread empty squares (a3, h3, h6,
   a6 in the start position). Elsewhere it only hovers. It never needs the board cleared or the game reset.
4. **Cameras check the teach. They never replace it.** After the teach, the wrist camera must see the board where the
   jaw put it, at the right size (42 mm squares), the same from two heights. If it does not, the wrist camera chain
   (hand-eye or joint angles) is off. The game's loop would then fail, so the procedure stops and says so.
5. **The last gate is the game's own code.** `yuan-closed-loop/cl.sh check` (the loop's board look, hover only) must
   find the board at 80 % or more of its hovers.
6. **A FAIL stops.** You can continue past it, but the report keeps the FAIL. Nothing is called calibrated while a gate
   fails.

## When to run what

| Situation | Command | Writes |
|---|---|---|
| Every session start, before a game | `scripts/long_arm/calibrate.sh check --fen "FEN"` | nothing |
| The board, the arm or the table moved; `check` FAILed | `scripts/long_arm/calibrate.sh full --fen "FEN"` | `calib/board_model_long.json` (after a yes, with a dated backup) |
| The light changed (day vs night, a lamp moved), or the cameras stage warns about brightness or colour cast | `scripts/long_arm/calibrate.sh colour` (no arm) | `calib/camera_color.json` (after a `y`, with a dated backup) |
| Optional, before `full` after a big move: where does the game loop think the board is? | `scripts/long_arm/calibrate.sh register --fen "FEN"` | nothing (prints the board's shift and yaw) |
| Practise the questions without the arm | `scripts/long_arm/calibrate.sh dry` | nothing |

`FEN` is the position on the board now (default: the start position). Run it in the ROBOT tmux window.

## Before you start (2 minutes)

- A person stands at the arm's power switch. E-stop: Space, Esc or q in the ROBOT window while the arm moves (it holds
  its pose). From another shell: `touch ~/Desktop/chess/chess-bot-long-arm/ESTOP` (delete the file to re-arm).
- Close every live camera window (ffplay/feh). The procedure opens the cameras itself. The Observe dashboard is fine,
  because it yields.
- USB: three UVC cameras on one controller run out of bandwidth (Dec 8). The side camera (NexiGo N60) wedges or flaps
  on a hub: on Dec 9 it disconnected 285 times in 20 minutes on hub port 1-13.4, next to the wrist camera. Plug it
  into its own laptop port, or unplug it. The procedure and the game run without it. Preflight counts the disconnects.
- The board-state service runs (`run_service.sh FEN`), so the cameras stage can check its read.

## The stages

Every stage prints its checks as `[PASS]`, `[WARN]` or `[FAIL]`, with the value and the limit. The limits are in
`calib_fit.GATES`; change them there and here together.

| # | Stage | Motion | Measures | Gate |
|---|---|---|---|---|
| 1 | preflight | none | Cameras plugged in; calibration files exist; each servo's status, torque limit, temperature and voltage; USB disconnects in the last 20 min; free disk | No missing file, no servo problem, 2 GB or more of disk. USB drops are a WARN. |
| 2 | cameras | none | Each camera delivers fresh frames; each fixed camera finds the board lattice (camera-pose-free, like the board-state service); light-square brightness and colour cast; the board-state service is fresh | Overhead: 5 or more frames/s and lattice found. Side camera problems are WARNs. |
| 2b | colour | none | Per fixed camera: auto exposure and auto white balance off; brightness (overhead: gain, side: exposure) until the light squares' brightest channel is at 200/255; the colour temperature that makes them most neutral; software gains to exact neutral. The light squares come from the lattice (no camera pose needed). | Cast 0.15 or less, brightness 150-235. Written only after a `y`; otherwise the old settings come back. |
| 3 | teach | **yes**, quarter speed | For each anchor, the commanded TCP with the jaw over the square centre (and the measured-joint TCP). Optional slow touch-down for height. | 3 or more anchors |
| 4 | fit | none | The board model moved (x, y, yaw) onto the taught centres; residual per anchor; implied square size; height from touch-downs | Worst anchor 3 mm or less; rms 2 mm or less; square size within 1.5 %; anchors span 4 or more files by 3 or more ranks; one anchor 15 mm or more off while the rest fit is named as taught on the wrong square. Written only after a "y". |
| 5 | wristchain | yes, hover only | The wrist camera over two taught squares at 100 and 150 mm: lattice corners, board offset from the model, square size | 6 or more corners; offset 4 mm or less; size within 2 %; the two heights agree within 3 mm |
| 6 | checkup | yes, hover only | The wrist camera at 120 mm over b2, g2, d4, e5, b7, g7, a5 and h4 (back ranks included) | Each square 3 mm or less from the model |
| 7 | loopcheck | yes, hover only | The game loop's own look (`cl.sh check --go-hover`) over c3, f3, d4, e5, c6 and f6 at 120 and 150 mm (the queen is 81 mm tall; the loop refuses hovers lower than the tallest piece + 35 mm), with the game's look options (`--prior-corners 1 --look-frames 3`) | Board pose found at 80 % or more of hovers; vision vs FK at the jaw: median 4 mm or less, worst 8 mm or less |

`check` runs 1, 2, 6 and 7. `full` runs 1-4 (with 2b) in one process, then 5-6 in a second (so it plans with the new model), then 7.
`colour` runs 1, 2 and 2b with the cameras only (the arm is not connected).

### Teaching an anchor (stage 3)

The arm goes 92 mm above where the model says the square is (high enough to clear a king). It saves a wrist photo and
an overhead photo, then asks:

- **High (92 mm):** is the jaw above the centre of the square?
  - Nudge: `f+10` moves toward the h-file, `r-5` toward rank 1, both in mm, at most 20 mm per line and 100 mm in all.
    `x`, `y` and `z` work too (robot frame).
  - `cam`: the wrist camera suggests a nudge. This only works when the model is already within half a square.
  - Enter: go down.
- **Low (15 mm above the model's top):** centre the jaw tip on the square centre exactly.
  - Nudges of at most 5 mm per line and 12 mm in all. No `z-`.
  - `up`: back to high.
  - Enter: record.
- **Touch-down** (optional, after recording, `t`): 1 mm per Enter. Slide a sheet of paper under the tip, and type `t`
  the moment it pinches. A jump in servo load also warns you. The jaw goes at most 10 mm below the board model's top
  (`--touch-below-mm`): the simulated arm does not stop at the board, so a missed `t` presses at most that far. It measures the board
  height at that square. The fit reports it as a WARN if it is more than 4 mm off the model; it is not applied
  automatically.

Other answers: `photo` (save the wrist and overhead photos now), `skip` (leave this anchor out), `abort` (lift and
park). Every question is a powered hold. No answer for 10 minutes (`--prompt-timeout`), or a servo at 65 °C or more
(`--max-temp`), lifts the jaw and parks the arm.

## Driving and watching it from an agent

- The session folder is `~/Desktop/chess/run_logs/calib/<date>_<time>_<mode>/`. The newest one's path is in
  `~/Desktop/chess/run_logs/calib/LATEST`.
- `status.json` holds the current `stage` and `waiting` (true while a question is open), plus `prompt_id`, `prompt`,
  `gates` (every stage's checks so far), `state` (`running` / `finished`) and `exit_code`.
- `events.jsonl` has one JSON per line: `start`, `stage_start`, `ask`, `answer` (with `source` keyboard or file),
  `motion`, `measure`, `gate`, `image`, `temps` (every 30 s while waiting), `warn`, `error`, `stale_answer`,
  `stage_end`. Watch it with `tail -f`, or with an agent's monitor on that file.
- Answer with `scripts/long_arm/calib_answer.sh 'f+2 r-1'`, or with `''` for Enter. The script writes
  `<prompt_id> <text>` to `<session>/answer`. An answer whose id is not the open question's is refused and logged as
  stale. Never use tmux send-keys for answers: a space or `q` sent while the arm moves is an e-stop.
- Photos to look at before answering a teach question: `teach_<sq>_high_wrist.jpg`, `teach_<sq>_low_wrist.jpg` (the
  jaw tips are at the bottom of the wrist image) and `teach_<sq>_*_overhead.jpg`. Looks: `look_<sq>_<height>.jpg` (red
  circles are where the model predicts lattice corners; green dots are where the camera confirmed them).
- At the end, `report.md` holds every gate of every stage, the loop check included.

## Writes, backups, undo

- `fit` writes `calib/board_model_long.json` only after a typed `y`. The previous file is kept as
  `calib/board_model_long.json.bak-<date>_<time>`, and the model's `notes.calibrate_<date>` records the session,
  anchors, residuals and backup. Undo: copy the backup back.
- Nothing else is written by the procedure today: camera colour, extrinsics and hand-eye are only measured (see below).

## Not done yet (do not assume these are covered)

- **Fixed-camera extrinsics** (`calib/extrinsics_long.json`) after a camera moves: not re-posed. The board-state
  service and the game loop do not need them. The runner's overhead reader and `white_balance.py` do. The plan: PnP
  of the lattice the camera sees against the taught board.
- **Wrist hand-eye refit** when stage 5 fails: not automated. The data for it is the session's `look_*` events (joints
  and corners) against the taught board. Tools: `fit_kinematics.py`, and `wrist_calib.py` on branch
  `wristcal/602-calib` (not on the rig branch).
- **Capture-tray slots, and a grasp test** (pick a pawn and put it back): not stages yet.
- **Using `register` as a seed:** it prints the board pose the loop sees. Applying it before the teach (to shorten
  the nudges) is not wired.

## History (why each step exists)

| Setup | What was done | What went wrong |
|---|---|---|
| Nov 21, stock arm, 27 mm board | ChArUco intrinsics; 12 limp touches (3.9 mm rms); self-driven hand-eye; white balance locked | Droop at full reach: a1/g2 13 mm low |
| Dec 3, long arm | LeLab calibration; 10 powered teleop touches (5.4 mm rms); `wrist-board` corrected the model by (-4.3, -9.6) mm; kinematic fit | Jaw shift and table level patched the next day |
| Dec 5, 42 mm board | Nominal tape model, then five `wrist-board --write` passes; then a limp touch session (80 points, 8.7 mm rms) replaced it | The overhead pose failed; the camera colour was never re-measured |
| Dec 7 | Ruler holds: powered moves landed 16.6 mm off and about 30 mm high against the limp-taught model; flat-top refit of joint offsets and board height | Rank 1 tip hangs about 10 mm low |
| Dec 8 | No recalibration; game vs Stockfish | NexiGo wedged on USB; king grasps missed |
| Dec 9 | Board, cameras and arm bumped | `wrist-board` found 0 corners; the game loop found no board pose; side camera flapping on USB. This procedure was written. |
