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
- `RESULTS.md`: every measured number · `PLAN.md`: schedule and decision points

## Setup

Tested on an Apple Silicon Mac. Two environments: a conda env for training and the robot, and a small venv for the MuJoCo viewer.

```bash
git clone https://github.com/flhkl1/chess-bot.git && cd chess-bot

# 1. Kripner's code (sim scene, IK expert, ground-truth checker)
git clone https://github.com/Kripner/vla-chess.git third_party/vla-chess

# 2. main env: torch (MPS), OpenCV, MuJoCo, LeRobot, Stockfish
bash setup/mac_env.sh && conda activate chess

# 3. viewer env (only for watch_expert.py; macOS needs mjpython)
python3.12 -m venv .venv-sim
.venv-sim/bin/pip install mujoco opencv-contrib-python numpy trimesh imageio
```

`setup/download_wheels.sh` and `setup/download_torch_cpu.sh` are only needed to fill an offline Linux-ARM sandbox.

## Data

Datasets are not in git. Put them under `data/`:

| Path | Source |
|---|---|
| `data/kripner_king/` | `huggingface-cli download Kripi/so101-chess-king-moves-real --repo-type dataset --local-dir data/kripner_king` |
| `data/chessred/` | ChessReD (Masouris & van Gemert, 2024): `annotations.json` + `images/` |

## Reproduce

Scripts in `src/board/` use paths relative to their folder; everything else runs from the repo root.

```bash
# board detection
(cd src/board && python eval_moved_board.py --mode synth --n 300 --out ../../results/board_synth)
(cd src/board && python eval_chessred.py --root ../../data/chessred --out ../../results/board_chessred2k)
(cd src/board && python eval_kripner.py --root ../../data/kripner_king --out ../../results/board_kripner)

# square classifier
python src/data/chessred.py export data/chessred --out data/crops_chessred --px 32
python src/classifier/train.py --data data/crops_chessred --task occupancy --epochs 5
python src/classifier/train.py --data data/crops_chessred --task piece --epochs 15

# calibration self-test (synthetic)
(cd src/robot && python test_calib.py)

# watch the simulated expert
.venv-sim/bin/mjpython src/sim/watch_expert.py --moves 6
```

Outputs land in `results/<experiment>/` (`summary.md`, `rows.json`, example images); numbers are collected in `RESULTS.md`.

## Development

`ruff check src && ruff format src` (config in `pyproject.toml`).
