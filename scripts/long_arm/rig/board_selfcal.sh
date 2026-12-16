#!/usr/bin/env bash
# Runs on the rig laptop (robot tmux session), arm checkout ~/Desktop/chess/chess-bot-long-arm. Needs: calibrate.sh loop/register,
# apply_register.py, register_tiebreak.py (this folder), the rig venv ~/Desktop/chess/chess-bot-ik-real/.venv, the cameras. Moves the arm.
# The board check with nobody watching (user 2026-12-16: "Bro is there any way the arm can calibrate itself by using the closed loop
# planner. Delete this whole calibration procedure" and "everything will run without you (Claude) monitoring").
#   board_selfcal.sh FEN    -> exit 0: the board model is good (checked, or re-registered and checked); 1: stop, a person must look
# 1. check: calibrate.sh loop (the game's wrist looks, hover only: the camera sees the jaw where the joints say it is), then the PIECE
#    check (register_tiebreak.py --hyp model: the pieces the wrist sees sit on their FEN squares under the model, not one square
#    over). The loop alone cannot see a whole-square error: its lattice is numbered from the model.
# 2. on a FAIL of either: calibrate.sh register (the wrist finds the board itself; --a1 dark rules out orthogonal one-square slips),
#    the piece check on the registration (diagonal slips: 12-16's runner-up), apply_register.py --write, then step 1 again.
set -u
FEN="${1:?usage: $0 FEN}"
ARM=~/Desktop/chess/chess-bot-long-arm
RIG="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PY=~/Desktop/chess/chess-bot-ik-real/.venv/bin/python
PASSF=~/Desktop/chess/run_logs/calib/LAST_CHECK_PASS
export CUDA_VISIBLE_DEVICES="" PYTHONPATH=$ARM/.yolo_pkgs
newest() { \ls -td ~/Desktop/chess/run_logs/calib/*_"$1" 2>/dev/null | head -1; }
pieces() { nice -n 10 "$PY" "$RIG/register_tiebreak.py" "$1" --hyp "$2" 2>&1 | grep -v -E 'amdgpu|^\s*$'; return "${PIPESTATUS[0]}"; }

check() {
  "$ARM/scripts/long_arm/calibrate.sh" loop --fen "$FEN" || { echo "CHECK: the wrist looks FAILED"; return 1; }
  local S; S=$(newest loop)
  echo "CHECK: the wrist looks passed ($S); the piece check:"
  pieces "$S" model || { echo "CHECK: the piece check FAILED (the model may be whole squares off)"; return 1; }
  echo "$S" > "$PASSF"
  echo "CHECK PASSED: $S"
}

check && exit 0
echo; echo "=== SELF-CALIBRATION: the wrist registers the board ==="
"$ARM/scripts/long_arm/calibrate.sh" register --fen "$FEN"
R=$(newest register)
[ -f "$R/loopcheck/check.json" ] || { echo "STOP: the registration wrote nothing ($R)"; exit 1; }
echo "the piece check on the registration ($R):"
pieces "$R" reg; rc=$?
[ "$rc" = 0 ] || { echo "STOP: the pieces do not confirm the registration (exit $rc): a person must look at $R"; exit 1; }
"$PY" "$ARM/scripts/long_arm/apply_register.py" "$R" --write || { echo "STOP: apply_register failed"; exit 1; }
echo; echo "=== the new board model, checked again ==="
check && exit 0
echo "STOP: the board check fails even after the self-calibration: a person must look"
exit 1
