#!/usr/bin/env bash
# The IK chess player (ik_chess/real/run.py) on Jack's LONG follower, with its own config (calib/ik_real_long.json: measured board, the arm's
# joint residuals, lift floor -7 deg = servo -17). Same arguments as run.py after the command, e.g.:
#   scripts/long_arm/ik.sh selfcheck --no-cameras
#   scripts/long_arm/ik.sh hover-test --squares e4,d5,a1,h1 --no-cameras                    # dry run: plans only, nothing moves
#   scripts/long_arm/ik.sh hover-test --squares e4,d5,a1,h1 --no-cameras --execute --slow   # REAL ARM, above the squares only (hover-test maps --execute to its hover mode)
#   scripts/long_arm/ik.sh play --no-read --no-cameras                                      # a game, you type your moves (no camera reading)
# Runs with the ik-real venv (scipy, mujoco); PYTHONPATH is emptied because Kripner's repo has a `chess` package that would shadow python-chess
# (ik_chess/real/paths.py appends it from VLA_CHESS instead).
set -euo pipefail
cd "$(dirname "$0")/../.."
. scripts/long_arm/real_arm_defaults.sh     # the real arm's settings (PR #610)
cmd="${1:?usage: $0 <run.py command> [args]}"; shift
export HF_LEROBOT_CALIBRATION="$PWD/calib/lerobot" VLA_CHESS="$HOME/Desktop/chess/chess-bot/third_party/vla-chess" PYTHONPATH="" MUJOCO_GL=egl
# One real-arm run at a time (2026-12-04: a second run opened the servo port while the first was mid-move; both died, "multiple access on port"):
# a run that drives the arm or opens the cameras holds this lock for its whole life (the descriptor survives the exec).
case " $* " in
  *" --execute "*|*" --hover "*|*" --cameras-only "*)
    lock="${XDG_RUNTIME_DIR:-/tmp}/ik_long_arm.lock"
    exec 9>"$lock"
    flock -n 9 || { echo "another real-arm run holds the arm and the cameras ($lock): not starting a second one" >&2; exit 3; } ;;
esac
exec "$HOME/Desktop/chess/chess-bot-ik-real/.venv/bin/python" ik_chess/real/run.py "$cmd" --config calib/ik_real_long.json "$@"
