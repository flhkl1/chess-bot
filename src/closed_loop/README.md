# Wrist closed loop

The wrist camera measures where the gripper really is over the board, and the arm corrects itself on the way down to a
piece and on the way down to its target square. The planner still does the large moves. The loop only translates the
TCP by a few millimetres at a time.

**Status: tested in simulation only. None of this has run on the real arm.**

| File | What it is |
|---|---|
| `controller.py` | the loop itself (`WristServo`); the same code drives the simulation and the real arm |
| `perceive.py` | camera pose from the board's inner corners (`src/board/corners`), piece position from PiecePose |
| `real_world.py` | the long-arm runner (`ik_chess/real`) as the loop's "world", with its own safety limits |
| `run_real.py` | the command for the real arm: `dry`, `check`, `pick` |
| `sim_pick.py` and the rest | the simulation benchmark (Blender renders + MuJoCo contact) and its figures |

This branch is `jack/long-arm-bringup` (merged up to 96ea6f04, 12-05 14:16) plus new files only: `src/closed_loop/`, `src/board/corners/`,
`src/board/lattice.py` and two checksum files. Nothing in `ik_chess/` or `calib/` is changed, so it merges into a newer
runner without conflicts.

## Weights

Two files, not in git (checksums in `weights/*/SHA256SUMS.txt`), each in the pre-release of the same name:

```
gh release download board-corners-v1 -R flhkl1/chess-bot -D weights/board-corners-v1/
gh release download piecepose-v1 -R flhkl1/chess-bot -D weights/piecepose-v1/
```

- `weights/board-corners-v1/board_corners_v1.pt` (24 MB), the board-corner model;
- `weights/piecepose-v1/pose_v1_mix.pt` (20 MB), PiecePose.

Both run on a CPU: about 0.1 s per board pose and 0.25 s per piece read on a laptop i5, same results as on a GPU.
`--device auto` (the default) picks CUDA only when torch sees one.

## Running it

Use the runner's own environment, from the repo root.

**1. `dry`: no hardware.** Two forms, run both first.

```
python src/closed_loop/run_real.py dry --config calib/ik_real_long.json --ideal --radius-mm 4.5 --square e2 --to e4
python src/closed_loop/run_real.py dry --config calib/ik_real_long.json --frame WRIST_FRAME.jpg --radius-mm 4.5 --square e4
```

The first needs no weights and no frame. Every look agrees with forward kinematics, so the whole pick and place runs on
the runner's twin, and it prints each jog the planner is asked for. The second loads both models and reads one still
wrist frame. A still frame cannot follow the twin, so it ends with `loop stopped: step ... mm sideways`; that is the
expected end. Both were run this way on a PC without the robot.

**2. `check`: with the arm, no descent.**

```
python src/closed_loop/run_real.py check --config calib/ik_real_long.json --hover --go-hover --i-am-at-the-robot \
    --fen FEN --square e4
```

The runner hovers over the square with its own hover (as `hover-test` does), one wrist frame is read, and the runner
parks the arm. It prints the TCP from forward kinematics, the TCP from vision, and the difference. That difference is
what the loop would correct. If it is over about 8 mm sideways, `pick` will refuse its first step, so look at the saved
frame before going on. Without `--go-hover` the command moves nothing: it reads where the arm already is (connecting
switches the torque on and holds the arm there). `--fen` must be the board as it really stands, because the planner
keeps clear of the pieces in it.

On the twin with a wrist frame recorded on 12-03 while the real arm hovered over e4, vision and forward kinematics
were 1.3 mm apart sideways (39 corners, 1.2 px rms). That is one frame against a planned pose, not a measurement.

**3. `pick`: live, one piece.** Someone must be at the robot with a hand on the power switch, whoever types the command.

```
python src/closed_loop/run_real.py pick --config calib/ik_real_long.json --execute --i-am-at-the-robot \
    --fen FEN --square e2 --to e4 --open-deg D --close-deg C --radius-mm R
```

`--open-deg` and `--close-deg` are the jaw angles of the push grasp for this piece. `--radius-mm` is the piece's radius
at the grasp height, measured with calipers. Start with a pawn in the middle of the board with no neighbours.

## What the loop may and may not do

- Every move is refused if it is more than 8 mm sideways from where the TCP is, more than 15 mm from the planner's
  hover point, or lower than 4 mm above the board (`--max-step-mm`, `--max-total-mm`).
- With no board pose before the plunge or before the release, it stops.
- After any refusal the arm lifts straight up and the runner parks it. If the jaw holds a piece, support it.
- The runner's own safety layer and e-stop stay in charge of every move (`session.execute`).

Things to know before the first live run:

- The step that brings the fixed pad next to the piece carries the open moving jaw 8 mm outward. With a neighbour on
  that side, open the jaw less or pass `--close-margin-mm 9` (the runner's plain push grasp).
- Leave the camera's auto exposure on. On a burnt (overexposed) board the corner model found 5 of 24 corners.
- The frames and a log of every look go to the run's recording folder (`closed_loop/`). Please keep them: they are
  what tells us why a run went the way it did.

Options marked EXPERIMENTAL in `--help` are off by default and were tuned in simulation only.

## Not ported from the simulation

The tested simulation version (v10) also reads the neighbours' positions, fuses several views of the piece, chooses
the grasp height by whether the jaw's position is verified, retries when the piece moved in the jaw, and picks the
piece up again when the look after the release shows it more than 3 mm off. `run_real.py` has none of these yet,
because the runner commands the jaw itself.

## Simulation results

Fresh seed, code frozen, run once (TEST 4, 18 picks per tier, pieces drawn over the whole board):

| | held at the first close | placed piece to square centre, median / p90 / max |
|---|---|---|
| closed loop, nominal arm errors | 16 of 18, 2 more after one retry | 0.7 / 1.7 / 2.3 mm |
| closed loop, 2x joint and 3x hand-eye error | 17 of 18, 1 not held | 1.1 / 2.0 / 2.4 mm |
| open loop, nominal / stress | 13 and 8 of 18 | 5.0 / 9.6 / 12.4 and 7.7 / 9.7 / 10.1 mm |

The simulated board has no hinge gap and its camera has no real noise, so expect the real numbers to be worse.
