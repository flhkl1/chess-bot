cd ~/Desktop/chess/chess-bot-long-arm || exit 1
tmux kill-session -t cal 2>/dev/null; pkill -x eog 2>/dev/null
rm -rf calib/photos/diagonal_all; mkdir -p calib/photos/diagonal_all
for f in calib/photos/diagonal_run1/*.jpg; do cp "$f" "calib/photos/diagonal_all/r1_$(basename $f)"; done
for f in calib/photos/diagonal/*.jpg; do cp "$f" "calib/photos/diagonal_all/r2_$(basename $f)"; done
echo "photos: $(ls calib/photos/diagonal_all | wc -l)"
export PYTHONPATH= VLA_CHESS=$HOME/Desktop/chess/chess-bot/third_party/vla-chess
~/Desktop/chess/chess-bot-ik-real/.venv/bin/python src/robot/calib_charuco.py calibrate "calib/photos/diagonal_all/*.jpg" --square_mm 30 --out calib/main42/nexigo_all.json 2>&1 | tail -4 | cut -c1-220
python3 -c "
import json; a=json.load(open('calib/main42/nexigo_all.json')); b=json.load(open('calib/camera_intrinsics_overhead.json'))
print('keys all:', sorted(a)[:14]); print('keys overhead file:', sorted(b)[:14])"
