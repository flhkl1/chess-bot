#!/bin/bash
# run_cal_sweep.sh SQUARES...   the unattended camera/kinematics sweep (#542): one process per square (cal_looks.py, --execute --slow), from the rig's
# checkout, holding the arm lock. Safety: after any failed square the arm is parked slowly (ik.sh probe --spots ''); after the 2nd failure the sweep
# stops; it stops when a servo reported over 50 C in the last run, or when ~/Desktop/chess/chess-bot-long-arm/ESTOP exists. Log: $LOG.
R=$HOME/Desktop/chess/chess-bot-long-arm
HERE=$(cd "$(dirname "$0")" && pwd)
LOG=${LOG:-$HOME/Desktop/chess/yuan-closed-loop/out/cal_sweep_$(date +%m%d_%H%M).log}
PY=$HOME/Desktop/chess/chess-bot-ik-real/.venv/bin/python
export HF_LEROBOT_CALIBRATION=$R/calib/lerobot VLA_CHESS=$HOME/Desktop/chess/chess-bot/third_party/vla-chess PYTHONPATH="" MUJOCO_GL=egl
cd "$R" || exit 1
fails=0
echo "sweep start $(date +%H:%M:%S): $*" | tee -a "$LOG"
for sq in "$@"; do
  [ -e "$R/ESTOP" ] && { echo "ESTOP file: stop" | tee -a "$LOG"; break; }
  before=$(ls -1d runs/2026* | tail -1)
  ( exec 9>"$XDG_RUNTIME_DIR/ik_long_arm.lock"; flock -w 60 9 || { echo "lock busy"; exit 3; }
    timeout 900 "$PY" "$HERE/cal_looks.py" --squares "$sq" --fen "${FEN:-8/8/8/8/8/8/8/8 w - - 0 1}" --execute --slow < /dev/null ) > "$LOG.$sq" 2>&1
  rc=$?
  run=$(ls -1d runs/2026* | tail -1); [ "$run" = "$before" ] && run=""
  n=$(grep -c "look, heading" "$LOG.$sq")
  tmax=$("$PY" - "$run" <<'PY' 2>/dev/null
import json, sys, os
p = os.path.join(sys.argv[1], "joints.jsonl") if sys.argv[1] else ""
t = [max(r["temp"]) for r in map(json.loads, open(p)) if r.get("temp")] if p and os.path.exists(p) else []
print(max(t) if t else -1)
PY
)
  echo "$(date +%H:%M:%S) $sq rc=$rc looks=$n run=$run tmax=$tmax" | tee -a "$LOG"
  if [ $rc -ne 0 ]; then
    fails=$((fails + 1))
    grep -E "Abort|stall|Error" "$LOG.$sq" | tail -2 | tee -a "$LOG"
    echo "  parking slowly" | tee -a "$LOG"
    ( exec 9>"$XDG_RUNTIME_DIR/ik_long_arm.lock"; flock -w 60 9 && timeout 300 scripts/long_arm/ik.sh probe --spots '' --execute --slow --no-cameras < /dev/null ) 2>&1 | grep -E "go home|done;|Abort|stall" | tee -a "$LOG"
    [ $fails -ge 2 ] && { echo "2nd failure: the arm part stops here" | tee -a "$LOG"; break; }
  fi
  if [ "${tmax%.*}" -gt 50 ] 2>/dev/null; then echo "servo at $tmax C: stop" | tee -a "$LOG"; break; fi
done
echo "sweep end $(date +%H:%M:%S) fails=$fails" | tee -a "$LOG"
