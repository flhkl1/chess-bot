cd ~/Desktop/chess/chess-bot-long-arm || exit 1
cp calib/wrist_aim_long.json calib/main42/wrist_aim_long.27mm.json
python3 - <<'PY'
import json
p = "calib/wrist_aim_long.json"; d = json.load(open(p))
d["samples"] = []; d["along_mm"] = 0.0; d["across_mm"] = 0.0
d["reset"] = "2026-12-06 main: samples cleared for the 42 mm board and the wooden pawn; the 27 mm-board d4 sample is in calib/main42/wrist_aim_long.27mm.json"
json.dump(d, open(p, "w"), indent=1); print("wrist_aim_long.json: samples reset (old kept)")
PY
rm -f /tmp/lookfifo calib/main42/look.log; mkfifo /tmp/lookfifo
cat > calib/main42/look_run.sh <<'RUN'
cd ~/Desktop/chess/chess-bot-long-arm
export HF_LEROBOT_CALIBRATION="$PWD/calib/lerobot" VLA_CHESS="$HOME/Desktop/chess/chess-bot/third_party/vla-chess" PYTHONPATH="" MUJOCO_GL=egl PYTHONUNBUFFERED=1
exec 3<>/tmp/lookfifo
flock -n /run/user/1000/ik_long_arm.lock ~/Desktop/chess/chess-bot-ik-real/.venv/bin/python scripts/long_arm/look_calib.py --config calib/ik_real_long.json --execute --square d4 <&3 2>&1 | grep --line-buffered -v -E 'WARNING:root|goal_pos|^\{|^ +.[a-z_]+.: \{' | tee calib/main42/look.log
echo "EXIT ${PIPESTATUS[0]}" >> calib/main42/look.log
sleep 1800
RUN
tmux has-session -t main42 2>/dev/null || tmux new-session -d -s main42 -n idle "sleep 86400"
tmux kill-window -t main42:look 2>/dev/null; tmux new-window -t main42 -n look "bash calib/main42/look_run.sh"
for i in $(seq 1 120); do grep -q -E "^CALIB:|^EXIT|Traceback" calib/main42/look.log 2>/dev/null && break; sleep 1; done
grep -v -E "^/tmp/ik_chess|^ \* |^=====|clearance|servo gains|grasp heights" calib/main42/look.log | tail -n 8 | cut -c1-200
