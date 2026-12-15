cd ~/Desktop/chess/chess-bot-long-arm || exit 1
for i in $(seq 1 60); do pgrep -x cheese >/dev/null && break; sleep 1; done
for i in $(seq 1 1800); do pgrep -x cheese >/dev/null || break; sleep 1; done
sleep 2
export PYTHONPATH= VLA_CHESS=$HOME/Desktop/chess/chess-bot/third_party/vla-chess HF_LEROBOT_CALIBRATION=$PWD/calib/lerobot
flock -n /run/user/1000/ik_long_arm.lock ~/Desktop/chess/chess-bot-ik-real/.venv/bin/python calib/main42/pose_overhead.py --write > calib/main42/pose2.log 2>&1; echo EXIT $? >> calib/main42/pose2.log
flock -n /run/user/1000/ik_long_arm.lock ~/Desktop/chess/chess-bot-ik-real/.venv/bin/python calib/main42/snap4.py runs/snaps/after_move > /dev/null 2>&1
