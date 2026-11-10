# Setup and reproduction

> **Linux and the robot:** use the README (`bash setup/linux_env.sh`, then `source setup/env.sh`).
> This page is the Mac setup and the commands that reproduce the perception results in RESULTS.md.

Tested on an Apple Silicon Mac. Two environments: a conda env for training and the robot, and a small venv for the MuJoCo viewer.

```bash
git clone https://github.com/flhkl1/chess-bot.git && cd chess-bot

# 1. Kripner's code (sim scene, IK expert, ground-truth checker)
git clone https://github.com/Kripner/vla-chess.git third_party/vla-chess

# 2. main env: torch (MPS), OpenCV, MuJoCo, LeRobot, Stockfish
bash setup/mac_env.sh && conda activate chess

# 3. viewer env (only for watch_expert.py; macOS needs mjpython)
uv venv -p 3.12 .venv-sim
uv pip install -p .venv-sim/bin/python "mujoco==3.12.0" opencv-python numpy trimesh imageio
# uv-made venvs: let mjpython find libpython
ln -sf "$(.venv-sim/bin/python -c 'import sysconfig;print(sysconfig.get_config_var("LIBDIR"))')/libpython3.12.dylib" .venv-sim/
```

`setup/download_wheels.sh` and `setup/download_torch_cpu.sh` are only needed to fill an offline Linux-ARM sandbox.

## Data

Datasets are not in git. Put them under `data/`:

| Path | Source |
|---|---|
| `data/kripner_king/` | `hf download Kripi/so101-chess-king-moves-real --repo-type dataset --local-dir data/kripner_king` |
| `data/chessred/` | ChessReD (Masouris & van Gemert, 2024): `annotations.json` + `images/` |

## Reproduce

Scripts in `src/board/` use paths relative to their folder; everything else runs from the repo root.

```bash
# board detection
(cd src/board && python eval_moved_board.py --mode synth --n 300 --out ../../results/board_synth)
(cd src/board && python eval_chessred.py --n 600 --out ../../results/board_chessred2k)
(cd src/board && python eval_kripner.py --every 6 --out ../../results/board_kripner)

# square classifier (ChessReD2K crops, official game-disjoint split)
python src/data/chessred.py export data/chessred --out data/crops_chessred2k --px 48
python src/classifier/train.py --data data/crops_chessred2k --task occupancy --arch resnet18 --epochs 8 --bs 256 --lr 1e-3 --out results/classifier_chessred_occ
python src/classifier/train.py --data data/crops_chessred2k --task piece --arch resnet18 --epochs 20 --bs 256 --lr 1e-3 --out results/classifier_chessred_piece

# king check on Kripner's frames (needs the two runs above)
(cd src/eval && python kripner_king_check.py)

# calibration self-test (synthetic)
(cd src/robot && python test_calib.py)

# watch the simulated expert
.venv-sim/bin/mjpython src/sim/watch_expert.py --moves 6
```

Outputs land in `results/<experiment>/` (`summary.md`, `rows.json`, example images); numbers are collected in `RESULTS.md`.

## Development

`ruff check src && ruff format src` (config in `pyproject.toml`).
