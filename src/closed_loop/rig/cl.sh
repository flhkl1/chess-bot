#!/usr/bin/env bash
# Yuan's wrist closed loop (src/closed_loop/run_real.py) with the runner's own environment: the same interpreter, exports
# and one-real-arm-run lock as scripts/long_arm/ik.sh, plus .yolo_pkgs (ultralytics) on the path.
#   cl.sh dry   --ideal --radius-mm 4.5 --square e2 --to e4          # no hardware
#   cl.sh check --hover --go-hover --i-am-at-the-robot --fen FEN --square e4     # REAL ARM, hover only
#   cl.sh pick  --execute --i-am-at-the-robot --fen FEN --square e2 --to e4 --open-deg D --close-deg C --radius-mm R   # REAL ARM
# CL_CFG picks another config (e.g. a copy without the overhead camera while something else holds it).
# CL_MAIN=play_loop.py runs the whole-game flow instead (game.sh does that).
# The loop's code is the copy in yuan-closed-loop/src (CL_SRC picks another, e.g. the checkout's own src); the runner, calib and
# weights are the checkout's (CL_REPO); CL_PY picks another interpreter.
set -euo pipefail
. "$(cd "$(dirname "$0")" && pwd)/../../../scripts/long_arm/real_arm_defaults.sh"     # the real arm's settings (PR #610)
cd "${CL_REPO:-$HOME/Desktop/chess/chess-bot-long-arm}"
cmd="${1:?usage: $0 dry|check|pick [args]   (CL_MAIN=play_loop.py: dry|play)}"; shift
export HF_LEROBOT_CALIBRATION="$PWD/calib/lerobot" VLA_CHESS="$HOME/Desktop/chess/chess-bot/third_party/vla-chess" PYTHONPATH="$PWD/.yolo_pkgs" MUJOCO_GL=egl PYTHONUNBUFFERED=1
case " $* " in
  *" --execute "*|*" --hover "*)
    lock="${XDG_RUNTIME_DIR:-/tmp}/ik_long_arm.lock"
    exec 9>"$lock"
    flock -n 9 || { echo "another real-arm run holds the arm and the cameras ($lock): not starting a second one" >&2; exit 3; } ;;
esac
exec "${CL_PY:-$HOME/Desktop/chess/chess-bot-ik-real/.venv/bin/python}" "${CL_SRC:-$HOME/Desktop/chess/yuan-closed-loop/src}/closed_loop/${CL_MAIN:-run_real.py}" "$cmd" --config "${CL_CFG:-calib/ik_real_long.json}" "$@"
