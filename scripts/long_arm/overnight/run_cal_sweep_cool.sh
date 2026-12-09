#!/bin/bash
# run_cal_sweep_cool.sh SQUARES...   run_cal_sweep.sh with cooling (#542): after each square, if any servo's recent temperature (median of the
# run's last 10 readings) is over HOT (46 C) the arm is parked and the sweep waits until every servo reads under COOL (42 C) again, reading the
# temperatures through a read-only connect every 2 min (max 40 min). A servo over 50 C at any reading still stops the sweep. Aborts as in
# run_cal_sweep.sh: slow park; the 2nd one stops the sweep. ~/Desktop/chess/chess-bot-long-arm/ESTOP stops it too.
R=$HOME/Desktop/chess/chess-bot-long-arm
HERE=$(cd "$(dirname "$0")" && pwd)
LOG=${LOG:-$HOME/Desktop/chess/yuan-closed-loop/out/cal_sweep_cool_$(date +%m%d_%H%M).log}
PY=$HOME/Desktop/chess/chess-bot-ik-real/.venv/bin/python
HOT=${HOT:-46}; COOL=${COOL:-42}
export HF_LEROBOT_CALIBRATION=$R/calib/lerobot VLA_CHESS=$HOME/Desktop/chess/chess-bot/third_party/vla-chess PYTHONPATH="" MUJOCO_GL=egl
cd "$R" || exit 1
temps() {   # "<recent median max> <absolute max>" of the newest run folder's joints.jsonl
  "$PY" - "$1" <<'PY' 2>/dev/null
import json, sys, os
import numpy as np
p = os.path.join(sys.argv[1], "joints.jsonl") if sys.argv[1] else ""
t = [r["temp"] for r in map(json.loads, open(p)) if r.get("temp")] if p and os.path.exists(p) else []
print(f"{int(np.median(np.array(t[-10:]), 0).max())} {int(np.array(t).max())}" if t else "-1 -1")
PY
}
fails=0
echo "sweep (cooling) start $(date +%H:%M:%S): $*" | tee -a "$LOG"
for sq in "$@"; do
  [ -e "$R/ESTOP" ] && { echo "ESTOP file: stop" | tee -a "$LOG"; break; }
  before=$(ls -1d runs/2026* | tail -1)
  ( exec 9>"$XDG_RUNTIME_DIR/ik_long_arm.lock"; flock -w 60 9 || { echo "lock busy"; exit 3; }
    timeout 900 "$PY" "$HERE/cal_looks.py" --squares "$sq" --fen "${FEN:-8/8/8/8/8/8/8/8 w - - 0 1}" --execute --slow < /dev/null ) > "$LOG.$sq" 2>&1
  rc=$?
  run=$(ls -1d runs/2026* | tail -1); [ "$run" = "$before" ] && run=""
  n=$(grep -c "look, heading" "$LOG.$sq")
  read -r trec tabs <<< "$(temps "$run")"
  echo "$(date +%H:%M:%S) $sq rc=$rc looks=$n run=$run temp_recent=$trec temp_max=$tabs" | tee -a "$LOG"
  if [ $rc -ne 0 ]; then
    fails=$((fails + 1))
    grep -E "Abort|stall|Error" "$LOG.$sq" | tail -2 | tee -a "$LOG"
    ( exec 9>"$XDG_RUNTIME_DIR/ik_long_arm.lock"; flock -w 60 9 && timeout 300 scripts/long_arm/ik.sh probe --spots '' --execute --slow --no-cameras < /dev/null ) 2>&1 | grep -E "go home|done;|Abort|stall" | tee -a "$LOG"
    [ $fails -ge 2 ] && { echo "2nd failure: the arm part stops here" | tee -a "$LOG"; break; }
  fi
  if [ "${trec:-0}" -gt 50 ] 2>/dev/null; then echo "servo at $trec C (recent): stop" | tee -a "$LOG"; break; fi
  if [ "${trec:-0}" -ge "$HOT" ] 2>/dev/null; then
    echo "  servo at $trec C: cooling at rest until < $COOL C" | tee -a "$LOG"
    for i in $(seq 1 20); do
      sleep 120
      tc=$( ( exec 9>"$XDG_RUNTIME_DIR/ik_long_arm.lock"; flock -w 60 9 && timeout 120 scripts/long_arm/ik.sh selfcheck --hardware --config calib/ik_real_long.json < /dev/null ) 2>&1 \
            | grep -oE "[0-9]+ C  [0-9.]+ V" | awk '{print $1}' | sort -n | tail -1 )      # the hottest servo, read-only (torque left as found)
      echo "  $(date +%H:%M:%S) cooling: $tc C" | tee -a "$LOG"
      [ "${tc:-99}" -ge 0 ] 2>/dev/null && [ "${tc:-99}" -lt "$COOL" ] && break
    done
  fi
done
echo "sweep (cooling) end $(date +%H:%M:%S) fails=$fails" | tee -a "$LOG"
