cd ~/Desktop/chess/chess-bot-long-arm || exit 1
xa=$(ls /run/user/1000/.mutter-Xwaylandauth* 2>/dev/null | head -1)
export PYTHONPATH="" VLA_CHESS="$HOME/Desktop/chess/chess-bot/third_party/vla-chess" HF_LEROBOT_CALIBRATION="$PWD/calib/lerobot" DISPLAY=:0 XAUTHORITY="$xa" XDG_RUNTIME_DIR=/run/user/1000 WAYLAND_DISPLAY=wayland-0
pkill -f "[c]alib/main42/live.py" 2>/dev/null; rm -f calib/main42/live.done
setsid nohup ~/Desktop/chess/chess-bot-ik-real/.venv/bin/python calib/main42/live.py > calib/main42/live.log 2>&1 < /dev/null &
sleep 6
pgrep -f "[c]alib/main42/live.py" >/dev/null && echo "LIVE VIEW RUNNING" || { echo "viewer failed:"; tail -n 4 calib/main42/live.log | cut -c1-220; }
