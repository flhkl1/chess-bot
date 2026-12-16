# Rig calibration: the arm calibrates itself (long arm, 42 mm board)

Since 2026-12-16 there is one procedure and nobody jogs the arm: `scripts/long_arm/calibrate.sh self --fen "FEN"`. The
manual teach (`full`, `corners`, `dry`: a person moving the arm to anchor squares) was removed. On 2026-12-16 Andrew
asked: "Bro is there any way the arm can calibrate itself by using the closed loop planner. Delete this whole
calibration procedure". `play_white.sh` runs the same check before every game.

Code: `scripts/long_arm/calibrate.sh` (the launcher), `scripts/long_arm/rig/board_selfcal.sh` (what `self` runs),
`scripts/long_arm/rig/register_tiebreak.py` (the piece check), `scripts/long_arm/apply_register.py` (writes the board
model), `scripts/long_arm/calib_loopcheck.py` (the gates of the wrist looks).

## What `self` does

Run it in the ROBOT tmux window with a person at the power switch. `FEN` is the position on the board now (default:
the start position). Pieces stay on the board.

1. **Check.** The game loop's own wrist looks (`calibrate.sh loop`: the arm hovers over c3, f3, d4, e5, c6 and f6 at 120
   and 150 mm and never descends). Gates: the board is found at 80 % or more of the hovers, and where the camera sees
   the jaw matches where the joints say it is (median 4 mm or less, worst 8 mm or less). Then the piece check
   (`register_tiebreak.py --hyp model`): the pieces the wrist camera sees must sit on their FEN squares under the board
   model, not one square over. The looks alone cannot see a whole-square error, because their lattice is numbered from
   the model.
2. **If the check passes:** `CHECK PASSED`, exit 0, and the session path goes to `run_logs/calib/LAST_CHECK_PASS`.
   Play.
3. **If the check fails:** `calibrate.sh register` (the wrist finds the board itself, with a1 dark ruling out
   one-square slips along a file or rank), then the piece check on that registration (it catches diagonal slips).
   If the pieces agree, `apply_register.py --write` writes `calib/board_model_long.json` (a dated
   `.pre_register_<date>_<time>` backup is kept next to it), and step 1 runs again.

**PASS** is exit 0: the board model was good, or was re-registered and then passed the check. **FAIL** is exit 1 with a
line starting `STOP`: the registration wrote nothing, the pieces do not confirm it, or the check still fails after the
new model. Nothing is called calibrated then; a person looks at the session folder named in the output (the
`look_*` photos show where the model predicts the lattice corners).

Reports go to `~/Desktop/chess/run_logs/calib/<date>_<time>_<mode>/` (`loop`, `register`); the newest path is in
`run_logs/calib/LATEST`. `loopcheck.log` and `loopcheck/check.json` hold the numbers.

## Known limit

`register` searches only about +-2 squares and +-8 degrees around the current board model. A board moved further than
that (or a new setup with no model) is not found: put the board back near its marks, or write a rough model first,
then run `self`.

## Other modes

| Mode | Use | Writes |
|---|---|---|
| `self --fen FEN` | The standard: check, and fix the board model if it fails | `calib/board_model_long.json` (dated backup) only on a FAIL that registration fixes |
| `check --fen FEN` | The older read-only stages (preflight, cameras, checkup, loop check) | nothing |
| `colour` | The light changed (day vs night, a lamp moved): camera color only, no arm | `calib/camera_color.json` (after a `y`, dated backup) |
| `loop`, `register` | The two building blocks of `self` | nothing |

`full`, `corners` and `dry` print one line and exit 2.

## Before you start

- A person stands at the arm's power switch. E-stop: Space, Esc or q in the ROBOT window while the arm moves (it holds
  its pose). From another shell: `touch ~/Desktop/chess/chess-bot-long-arm/ESTOP` (delete the file to re-arm).
- Close every live camera window (ffplay/feh). The procedure opens the cameras itself.
- USB: three UVC cameras on one controller run out of bandwidth. The side camera (NexiGo N60) wedges on a hub; plug it
  into its own laptop port, or unplug it.

## Undo

Copy the newest `calib/board_model_long.json.pre_register_*` backup over `calib/board_model_long.json`.

## History

| Setup | What was done | What went wrong |
|---|---|---|
| Nov 21, stock arm, 27 mm board | ChArUco intrinsics; 12 limp touches (3.9 mm rms); self-driven hand-eye; white balance locked | Droop at full reach: a1/g2 13 mm low |
| Dec 3, long arm | LeLab calibration; 10 powered teleop touches (5.4 mm rms); `wrist-board` corrected the model; kinematic fit | Jaw shift and table level patched the next day |
| Dec 5, 42 mm board | Nominal tape model, five `wrist-board --write` passes, then a limp touch session (80 points, 8.7 mm rms) | The overhead pose failed; camera color never re-measured |
| Dec 7 | Ruler holds: powered moves landed 16.6 mm off and about 30 mm high against the limp-taught model | Rank 1 tip hangs about 10 mm low |
| Dec 9 | Board, cameras and arm bumped; a manual teach procedure was written | `wrist-board` found 0 corners; the game loop found no board pose |
| Dec 16 | The manual teach was removed; the arm registers the board itself (`self`). It passed that morning (median 2.9 mm) and the day's games ran on it | A board moved more than about 2 squares is not found (see Known limit) |
