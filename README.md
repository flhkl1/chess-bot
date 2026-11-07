# Chess robot that works when the board moves

**Goal:** an SO-101 robot arm that plays chess on a board that can sit anywhere on the table, not only where it was during training.

## The problem

We build on [Kripner's SO-101 chess system](https://github.com/Kripner/vla-chess). His arm reaches above a square using fixed, hard-coded square positions, then a learned policy (π0.5) does the final pick and place. If the board moves, the arm reaches for where the squares used to be, and the move fails.

## Our approach

Find the board with the overhead camera before each move, then compute where every square really is:

```
camera image → detect board (geometry) → where each square is → arm reaches above it → π0.5 picks / places
                                       → 64 square images → CNN: what's on each square → chess engine picks the move
```

**Hypothesis:** with the board's true position, the system works at new board positions without retraining π0.5.

## What we will measure

| Condition | Move success, trained positions | Move success, new positions |
|---|---|---|
| Kripner's fixed-board system | | |
| + board detection, same policy | | |
| + fine-tuning on moved-board demos (only if needed) | | |

## Layout

- `src/board/`: board detection and its evaluations
- `src/classifier/`: square classifier (empty/occupied, then piece type)
- `src/data/`: dataset loaders (Kripner's recordings, ChessReD photos)
- `src/sim/`: MuJoCo simulation, built on Kripner's (`third_party/vla-chess`)
- `src/robot/`: camera and arm calibration
- `RESULTS.md`: every measured number · `PLAN.md`: schedule and decision points · `docs/SETUP.md`: install, data, reproduce

## Watch the simulator

```
.venv-sim/bin/mjpython src/sim/watch_expert.py --moves 6
```

Datasets go in `data/` (not in git): [Kripner's king moves](https://huggingface.co/datasets/Kripi/so101-chess-king-moves-real) and ChessReD. Setup steps are in `docs/SETUP.md`.
