cd ~/Desktop/chess/chess-bot-long-arm || exit 1
LOG=calib/main42/pp_$1.log; rm -f $LOG
export HF_LEROBOT_CALIBRATION="$PWD/calib/lerobot" VLA_CHESS="$HOME/Desktop/chess/chess-bot/third_party/vla-chess" PYTHONPATH="" MUJOCO_GL=egl PYTHONUNBUFFERED=1
flock -n /run/user/1000/ik_long_arm.lock ~/Desktop/chess/chess-bot-ik-real/.venv/bin/python calib/main42/pickplace.py $1 2>&1 | grep --line-buffered -v -E 'WARNING:root|goal_pos|^\{|^ +.[a-z_]+.: \{' | tee $LOG
echo "EXIT ${PIPESTATUS[0]}" >> $LOG
sleep 900
