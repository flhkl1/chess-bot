#!/bin/bash
# After dibs job 405 (pose2_s) has finished: infer with the pose-2 board model + the same detect model, then score.  Run from the data checkout (chess-bot-pieces).
set -e
PY=/home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python
D=/home/andrew/berkeley/cs180/final_project/chess-bot-yolo/src/pieces/yolo
W=/home/andrew/berkeley/cs180/final_project/yolo_work
ENVV="env PYTHONPATH=/home/andrew/berkeley/cs180/final_project/yolo_pkgs YOLO_AUTOINSTALL=false YOLO_CONFIG_DIR=$W/ultralytics_cfg"
SETS=video_val,chessred_val,video_test,chessred_test,fenit,chessq,kripner,video_all_yunker,video_all_chessflow
dibs run --cpus 3 --mem 3G --vram 2G --time 20m --name yolo-infer-s2 -- $ENVV $PY $D/infer.py --pose $W/runs/pose2_s/weights/best.pt --pose_imgsz 800 --detect $W/runs/detect_s/weights/best.pt --tag s2 --sets $SETS
for spec in "A:video_test,video_val,chessred_val" "B:chessred_test,fenit,chessq" "C:video_all_yunker,video_all_chessflow"; do
  dibs submit --cpus 3 --mem 3G --time 15m --name yolo-score2-${spec%%:*} -o $W/score_s2_${spec%%:*}.log -- $PY $D/score_sets.py --tag s2 --thr 0.25 --part ${spec%%:*} --sets ${spec#*:}
done
dibs submit --cpus 2 --mem 3G --time 8m --name yolo-kripner2 -o $W/kripner_s2.log -- $PY $D/score_kripner.py --tag s2 --thr 0.25
