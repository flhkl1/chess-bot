cd ~/Desktop/chess/chess-bot-long-arm || exit 1
xa=$(ls /run/user/1000/.mutter-Xwaylandauth* 2>/dev/null | head -1)
export DISPLAY=:0 XAUTHORITY="$xa" XDG_RUNTIME_DIR=/run/user/1000 WAYLAND_DISPLAY=wayland-0 DBUS_SESSION_BUS_ADDRESS=unix:path=/run/user/1000/bus
setsid nohup gnome-terminal --title "TOUCH POINTS (fixed jaw)" -- bash -c 'cd ~/Desktop/chess/chess-bot-long-arm; export PYTHONPATH= VLA_CHESS=$HOME/Desktop/chess/chess-bot/third_party/vla-chess HF_LEROBOT_CALIBRATION=$HOME/Desktop/chess/chess-bot-long-arm/calib/lerobot; flock /run/user/1000/ik_long_arm.lock ~/Desktop/chess/chess-bot-ik-real/.venv/bin/python calib/main42/rec_pts.py calib/main42/touch_pts.jsonl; exec bash' > /dev/null 2>&1 < /dev/null &
sleep 3; pgrep -af "[r]ec_pts.py" | cut -c1-60 && echo "recorder window open"
