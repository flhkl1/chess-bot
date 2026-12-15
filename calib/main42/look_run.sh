cd ~/Desktop/chess/chess-bot-long-arm
export HF_LEROBOT_CALIBRATION="$PWD/calib/lerobot" VLA_CHESS="$HOME/Desktop/chess/chess-bot/third_party/vla-chess" PYTHONPATH="" MUJOCO_GL=egl PYTHONUNBUFFERED=1
exec 3<>/tmp/lookfifo
flock -n /run/user/1000/ik_long_arm.lock ~/Desktop/chess/chess-bot-ik-real/.venv/bin/python scripts/long_arm/look_calib.py --config calib/ik_real_long.json --execute --square d4 <&3 2>&1 | grep --line-buffered -v -E 'WARNING:root|goal_pos|^\{|^ +.[a-z_]+.: \{' | tee calib/main42/look.log
echo "EXIT ${PIPESTATUS[0]}" >> calib/main42/look.log
sleep 1800
