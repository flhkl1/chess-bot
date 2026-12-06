#!/bin/bash
# PiecePose v1, stage 1: wait until NEED render chunks are finished (default 20), end the render after the chunks in progress, convert the frames,
# train on synthetic images only (exact labels, strong augmentation), then score the model and draw what it reads on our own rig photos.
# Log: ~/chess180/logs/run_v1_stage1.log. To cancel before it starts training: pkill -f "run_v1_stage[1].sh".
cd ~/chess180
export YOLO_CONFIG_DIR=$HOME/chess180/work/ultra_cfg
PY=$HOME/chess180/.venv/bin/python
SRC=$HOME/chess180/chess-bot/src/pieces/yolo/canon
W=$HOME/chess180/work
LOG=$HOME/chess180/logs/run_v1_stage1.log
echo "[stage1] waiting for ${NEED:-20} chunks $(date)" >> $LOG
while [ $(ls $W/synth/v1/part*/DONE 2>/dev/null | wc -l) -lt ${NEED:-20} ] && pgrep -f "run_synth_v[1].sh" > /dev/null; do sleep 60; done
touch $W/synth/v1/STOP
while pgrep -f "run_synth_v[1].sh" > /dev/null; do sleep 30; done
rm -f $W/synth/v1/STOP
echo "[stage1] render ended with $(ls $W/synth/v1/part*/DONE | wc -l) chunks $(date)" >> $LOG
$PY $SRC/synth/add_synth.py --synth $W/synth/v1 --out $W/pose_synth_v1 --workers 12 >> $LOG 2>&1
$PY $SRC/synth/make_mix.py --out $W/pose_v1_sim --val $W/pose_canon --train $W/pose_synth_v1 >> $LOG 2>&1
cd $W
echo "[stage1] training $(date)" >> $LOG
$PY $SRC/train_pose.py --data $W/pose_v1_sim/data.yaml --model $W/yolo11s-pose.pt --name pose_v1_sim --recipe v1 --epochs 20 --close-mosaic 3 --workers 10 >> $HOME/chess180/logs/train_pose_v1_sim.log 2>&1
echo "[stage1] trained $(date)" >> $LOG
$PY $SRC/score_local.py --weights $W/runs/pose_v1_sim/weights/last.pt --tag pose_v1_sim --sets rig_overhead,rig_diagonal,chessred_val,fenit,chessq,chessred_test,video_test,kripner >> $HOME/chess180/logs/score_v1_sim.log 2>&1
$PY $SRC/rig_show.py --weights $W/runs/pose_v1_sim/weights/last.pt --out $W/rig_show_v1_sim --session $HOME/chess180/rig_data/20261203/20261203_190618 >> $LOG 2>&1
echo "[stage1] end $(date)" >> $LOG
echo STAGE1_DONE >> $LOG
