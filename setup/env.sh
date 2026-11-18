# Source this in every new shell, from the repo root:   source setup/env.sh
# Activates the venv and points Kripner's code and LeRobot at this repo's folders.
_here="${BASH_SOURCE[0]:-$0}"
export CHESS_BOT_ROOT="$(cd "$(dirname "$_here")/.." && pwd)"
unset _here
export VLA_CHESS="$CHESS_BOT_ROOT/third_party/vla-chess"         # Kripner's simulator, planner and trainer
export HF_LEROBOT_HOME="$CHESS_BOT_ROOT/data/lerobot"             # datasets (LeRobot's layout)
export HF_LEROBOT_CALIBRATION="$CHESS_BOT_ROOT/calib/lerobot"     # arm calibrations, committed: the team
                                                                 # shares one robot
export CHESS_CKPT="${CHESS_CKPT:-$CHESS_BOT_ROOT/checkpoints/pi05_king_reach_v1}"
export PYTHONPATH="$VLA_CHESS${PYTHONPATH:+:$PYTHONPATH}"
# guard: lerobot-teleoperate / lerobot-record refuse to run with the LONG follower (use teleop_long.py / record_long.py); see setup/long_arm_guard.sh
. "$CHESS_BOT_ROOT/setup/long_arm_guard.sh"
if [ -f "$CHESS_BOT_ROOT/.venv/bin/activate" ]; then
  . "$CHESS_BOT_ROOT/.venv/bin/activate"
else
  echo "no .venv yet: run  bash setup/linux_env.sh  first"
fi
