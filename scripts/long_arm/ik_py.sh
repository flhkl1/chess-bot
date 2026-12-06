#!/usr/bin/env bash
# Run a Python script with the ik-real venv and the long arm's environment (like ik.sh, for the scripts/long_arm/*.py tools):
#   scripts/long_arm/ik_py.sh scripts/long_arm/pose_fixed_cams.py --write
set -euo pipefail
cd "$(dirname "$0")/../.."
export HF_LEROBOT_CALIBRATION="$PWD/calib/lerobot" VLA_CHESS="$HOME/Desktop/chess/chess-bot/third_party/vla-chess" PYTHONPATH="" MUJOCO_GL=egl
exec "$HOME/Desktop/chess/chess-bot-ik-real/.venv/bin/python" "$@"
