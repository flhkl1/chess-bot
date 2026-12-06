#!/bin/bash
# PiecePose v1, stage 2: relabel the real training photos with the stage-1 model (class from the FEN, box and keypoints from the model; skipped when
# already done), mix them with the synthetic set (about 3 synthetic : 1 real), train on from the stage-1 weights with the strong recipe, then score
# the model and draw what it reads on our own rig photos.
# Log: ~/chess180/logs/run_v1_stage2.log. To cancel: pkill -f "run_v1_stage[2].sh"; pkill -f "train_pos[e].py".
cd ~/chess180
export YOLO_CONFIG_DIR=$HOME/chess180/work/ultra_cfg
PY=$HOME/chess180/.venv/bin/python
SRC=$HOME/chess180/chess-bot/src/pieces/yolo/canon
W=$HOME/chess180/work
LOG=$HOME/chess180/logs/run_v1_stage2.log
N=${NAME:-pose_v1_mix}
echo "[stage2] start $(date)" >> $LOG
[ -f $W/pose_real_v1/relabel.json ] || $PY $SRC/synth/relabel_real.py --weights $W/runs/pose_v1_sim/weights/last.pt --ds $W/pose_canon --out $W/pose_real_v1 --cap 10 2>&1 | grep -av "^  [0-9]" >> $LOG
$PY $SRC/synth/make_mix.py --out $W/$N --val $W/pose_canon --train $W/pose_synth_v1 --train $W/pose_real_v1 >> $LOG 2>&1
cd $W
echo "[stage2] training $(date)" >> $LOG
$PY $SRC/train_pose.py --data $W/$N/data.yaml --model $W/runs/pose_v1_sim/weights/last.pt --name $N --recipe v1 --epochs ${EPOCHS:-15} --close-mosaic 3 --workers 10 >> $HOME/chess180/logs/train_$N.log 2>&1
echo "[stage2] trained $(date)" >> $LOG
$PY $SRC/score_local.py --weights $W/runs/$N/weights/last.pt --tag $N --sets rig_overhead,rig_diagonal,chessred_val,fenit,chessq,chessred_test,video_test,kripner >> $HOME/chess180/logs/score_$N.log 2>&1
$PY $SRC/rig_show.py --weights $W/runs/$N/weights/last.pt --out $W/rig_show_$N --session $HOME/chess180/rig_data/20261203/20261203_190618 2>&1 | grep -av "libpng" >> $LOG
echo "[stage2] end $(date)" >> $LOG
echo STAGE2_DONE >> $LOG
