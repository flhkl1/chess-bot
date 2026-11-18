#!/usr/bin/env bash
# One-time setup on Linux: a venv (.venv) for the simulator, the real robot, the tools and the tests,
# plus Kripner's code pinned to the commit our checkpoint was trained with.
#   bash setup/linux_env.sh          then, in every new shell:   source setup/env.sh
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"
VLA_COMMIT=0990d84d4a39   # same as src/policy/train_pi05.ipynb

free_gb=$(df -BG --output=avail . | tail -1 | tr -dc '0-9')
echo "free disk: ${free_gb} GB (the venv needs ~8 GB, a checkpoint ~10 GB)"
if [ "$free_gb" -lt 12 ]; then echo "not enough free disk space; stopping"; exit 1; fi
command -v uv >/dev/null || { echo "install uv first:  curl -LsSf https://astral.sh/uv/install.sh | sh"; exit 1; }

if [ ! -d third_party/vla-chess/.git ]; then
  git clone https://github.com/Kripner/vla-chess.git third_party/vla-chess
fi
git -C third_party/vla-chess checkout -q "$VLA_COMMIT"
echo "Kripner's code: third_party/vla-chess @ $(git -C third_party/vla-chess rev-parse --short HEAD)"

[ -x .venv/bin/python ] || uv venv .venv --python 3.12
# pi = pi0.5, dataset = recording/training, feetech = the SO-101 servos. mujoco is pinned like Kripner's.
PYTHONPATH= UV_LINK_MODE=hardlink uv pip install -p .venv/bin/python \
  "lerobot[pi,dataset,feetech]==0.6.1" "mujoco==3.12.0" trimesh imageio accelerate matplotlib pytest \
  chess   # python-chess (game rules + Stockfish); Kripner's package is also called chess, see src/game/

# The policy loader reads feature names from a dataset's meta/ folder: Kripner's real dataset has the
# same schema as our checkpoint and its meta/ is a few MB (the frames are not downloaded).
. setup/env.sh
hf download Kripi/so101-chess-king-moves-real --repo-type dataset --include "meta/*" \
  --local-dir "$HF_LEROBOT_HOME/Kripi/so101-chess-king-moves-real" >/dev/null
echo "dataset metadata: $HF_LEROBOT_HOME/Kripi/so101-chess-king-moves-real/meta"

python -c "import torch, lerobot, mujoco; print('torch', torch.__version__, '| cuda', torch.cuda.is_available(), '| lerobot', lerobot.__version__, '| mujoco', mujoco.__version__)"
echo "done. In every new shell:  source setup/env.sh"
