cd ~/Desktop/chess/chess-bot-long-arm || exit 1
[ -d calib/photos/diagonal ] && command mv -n calib/photos/diagonal calib/photos/diagonal_run1
SRC=/dev/v4l/by-id/usb-webcamvendor_NexiGo_N60_FHD_Webcam_Apr_10_2024-10:29:26-N60V1-video-index0
tmux kill-session -t cal 2>/dev/null
tmux new-session -d -s cal -n side "export PYTHONPATH= VLA_CHESS=\$HOME/Desktop/chess/chess-bot/third_party/vla-chess; ~/Desktop/chess/chess-bot-ik-real/.venv/bin/python src/robot/calib_autocapture.py --camera diagonal --source $SRC --square_mm 30 --n 27 --max_per_cell 3 --no_window --out calib/camera_intrinsics_diagonal_nexigo.json --model 'NexiGo N60 FHD' 2>&1 | tee calib/main42/cal_side2.log; sleep 1800"
sleep 5; tail -n 2 calib/main42/cal_side2.log | cut -c1-150; pgrep -x eog >/dev/null && echo "preview window still open"
