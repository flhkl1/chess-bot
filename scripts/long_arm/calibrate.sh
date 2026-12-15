#!/usr/bin/env bash
# THE standard calibration procedure for the long-arm rig (docs/CALIBRATION.md). Run it in the ROBOT window (tmux), a person
# at the power switch. Every stage prints its numbers and PASS / WARN / FAIL; a FAIL stops (you choose: continue or stop).
#
#   scripts/long_arm/calibrate.sh check    --fen FEN   # EVERY session start: nothing is written. If it PASSes, play.
#   scripts/long_arm/calibrate.sh full     --fen FEN   # after ANY setup change (board / camera / arm moved, check FAILed)
#   scripts/long_arm/calibrate.sh colour               # the light changed (day / night / lamp): camera colour only, no arm
#   scripts/long_arm/calibrate.sh register --fen FEN   # optional, before full: the game loop finds the board from wrist looks
#   scripts/long_arm/calibrate.sh dry      --fen FEN   # the whole flow on the twin (no arm, no cameras): try the prompts
#
# FEN = the position on the board now (default: the start position). Pieces may stay on the board: the arm teaches on EMPTY
# squares and only hovers elsewhere. Extra arguments go to every run.py calibrate call (e.g. --anchors a3,h3,h6,a6).
# Watch / answer from another shell (an agent): status in $(cat ~/Desktop/chess/run_logs/calib/LATEST)/status.json,
# every event in .../events.jsonl, answer with scripts/long_arm/calib_answer.sh 'TEXT'. E-stop: Space/Esc/q here while
# the arm moves, or: touch ~/Desktop/chess/chess-bot-long-arm/ESTOP
set -uo pipefail
cd "$(dirname "$0")/../.."
mode="${1:?usage: $0 check|full|colour|register|dry [--fen FEN] [run.py calibrate args]}"; shift
FEN="rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR w KQkq - 0 1"
EXTRA=()
while [ $# -gt 0 ]; do
  case "$1" in
    --fen) FEN="$2"; shift 2 ;;
    *) EXTRA+=("$1"); shift ;;
  esac
done
S="$HOME/Desktop/chess/run_logs/calib/$(date +%Y%m%d_%H%M%S)_$mode"
mkdir -p "$S"
export CUDA_VISIBLE_DEVICES="" __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/50_mesa.json PYTHONUNBUFFERED=1
IK=scripts/long_arm/ik.sh
PY="$HOME/Desktop/chess/chess-bot-ik-real/.venv/bin/python"
REAL=(--execute --slow)
[ "$mode" = dry ] && REAL=(--no-cameras)
[ "$mode" = colour ] && REAL=(--cameras-only)
calib() { "$IK" calibrate --fen "$FEN" --session "$S" "${REAL[@]}" "${EXTRA[@]}" --stages "$1"; }
countdown() { for i in 8 7 6 5 4 3 2 1; do printf "\r%s in %d s (Ctrl-C = cancel, nothing moves yet) " "$1" "$i"; sleep 1; done; echo; }

loopcheck() {   # the GAME's own wrist looks (Yuan's closed loop, the code that failed today): hover only, never descends
  local squares="$1" extra="${2:-}"
  echo; echo "=== STAGE loopcheck (MOTION, hover only): the game loop's own board look over $squares at 120 and 150 mm ==="
  countdown "loop check"
  CL_MAIN=run_real.py "$HOME/Desktop/chess/yuan-closed-loop/cl.sh" check --hover --go-hover --i-am-at-the-robot --fen "$FEN" \
    --heights-mm 120,150 --squares "$squares" --device cpu --prior-corners 1 --look-frames 3 \
    --pose_weights "$PWD/weights/piecepose-v2-set42/pose_v2_set42.pt" $extra --out "$S/loopcheck" 2>&1 | grep --line-buffered -v -E "amdgpu.ids|ik_chess_meshes" | tee "$S/loopcheck.log"
  "$PY" scripts/long_arm/calib_loopcheck.py "$S"
}

case "$mode" in
  dry)
    calib preflight,teach,fit ;;
  check)
    calib preflight,cameras,checkup || { echo "CHECK FAILED: see $S/report.md (run: $0 full)"; exit 1; }
    loopcheck "c3,f3,d4,e5,c6,f6" || exit 1
    echo "CHECK PASSED: play. Report: $S/report.md" ;;
  colour)
    calib preflight,cameras,colour || { echo "COLOUR NOT TUNED: $S/report.md"; exit 1; }
    echo "COLOUR DONE: $S/report.md" ;;
  full)
    calib preflight,cameras,colour,teach,fit || { echo "STOPPED before the board was confirmed: $S/report.md"; exit 1; }
    calib wristchain,checkup || { echo "THE BOARD IS TAUGHT BUT THE WRIST CAMERA CHAIN FAILED: $S/report.md (docs/CALIBRATION.md: wrist chain)"; exit 1; }
    loopcheck "c3,f3,d4,e5,c6,f6" || exit 1
    echo "CALIBRATION PASSED: play. Report: $S/report.md" ;;
  loop)
    loopcheck "c3,f3,d4,e5,c6,f6" ;;
  register)
    loopcheck "c3,f3,f6,c6,d4,e5" "--register --a1 dark" ;;
  *) echo "unknown mode $mode"; exit 2 ;;
esac
