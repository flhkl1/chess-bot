cd ~/Desktop/chess/chess-bot-long-arm || exit 1
for b in eog eom feh ristretto gthumb; do command -v $b >/dev/null && { V=$b; break; }; done; echo "viewer: ${V:-none}"
SRC=/dev/v4l/by-id/usb-webcamvendor_NexiGo_N60_FHD_Webcam_Apr_10_2024-10:29:26-N60V1-video-index0
mkdir -p calib/photos
tmux kill-session -t cal 2>/dev/null
tmux new-session -d -s cal -n side "export PYTHONPATH= VLA_CHESS=\$HOME/Desktop/chess/chess-bot/third_party/vla-chess; ~/Desktop/chess/chess-bot-ik-real/.venv/bin/python src/robot/calib_autocapture.py --camera diagonal --source $SRC --square_mm 30 --n 25 --no_window --out calib/camera_intrinsics_diagonal_nexigo.json --model 'NexiGo N60 FHD' 2>&1 | tee calib/main42/cal_side.log; sleep 1800"
sleep 6; tail -n 5 calib/main42/cal_side.log | cut -c1-200; ls -la calib/photos/preview_diagonal.jpg 2>&1 | cut -c30-120
xa=$(ls /run/user/1000/.mutter-Xwaylandauth* 2>/dev/null | head -1)
export DISPLAY=:0 XAUTHORITY="$xa" XDG_RUNTIME_DIR=/run/user/1000 WAYLAND_DISPLAY=wayland-0 DBUS_SESSION_BUS_ADDRESS=unix:path=/run/user/1000/bus
if [ -n "$V" ]; then setsid nohup $V calib/photos/preview_diagonal.jpg > /dev/null 2>&1 < /dev/null & sleep 2; pgrep -x $V >/dev/null && echo "preview window open ($V)"; fi
