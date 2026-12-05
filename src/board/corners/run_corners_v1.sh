#!/bin/bash
# Board-corner model v1: train, then score once on every test set.
# Render stopped early (Yuan, 21:10): parts 00-05 complete (6,000), parts 06-08 about 460 each.
# Real photos: items_v2 = chessred2k labels re-fitted to the saddles (refine_real.py; the clicked corners were ~9 px off).
# Train: renders part00-05 + real photos (combined_train) + robot hover run 20261203_203735 (board-checked labels).
# Checkpoint choice: val only (part06 renders, combined_val photos). Tests: part07+08 renders, combined_test photos, robot hover run
# 20261203_204318, the 68 hand-held wrist frames, robot pick runs 20261203_211754 and 20261203_212926.
cd ~/chess180/work
export YOLO_CONFIG_DIR=~/chess180/work/ultra_cfg
B=~/chess180/cb_branch/src/board/corners
echo "[corners v1] train start $(date)"
~/chess180/.venv/bin/python $B/train.py --synth "synth/wrist_v1/part0[0-5]" --real corners/real_train/items_v2.jsonl \
  --robot corners/robot_20261203_203735/items.jsonl --robot_share 0.3 --jaws corners/jaws \
  --val_synth synth/wrist_v1/part06 --val_real corners/real_val/items_v2.jsonl --out corners/runs/v1 \
  --epochs 24 --per_epoch 30000 --batch 32 --workers 14 2>&1 | grep -av --line-buffered libpng
echo "[corners v1] eval start $(date)"
~/chess180/.venv/bin/python $B/eval_all.py --ckpt corners/runs/v1/best.pt --out corners/eval_v1 \
  --synth_test synth/wrist_v1/part07 synth/wrist_v1/part08 \
  --real_test corners/real_test/items_v2.jsonl --robot_test corners/robot_20261203_204318/items.jsonl \
  --handheld ~/chess180/rig_data/20261203/20261203_190618 \
  --seq ~/chess180/rig_data/20261203/robot_sel/20261203_211754 ~/chess180/rig_data/20261203/robot_sel/20261203_212926 \
  --calib ~/chess180/cb_branch/calib 2>&1 | grep -av --line-buffered libpng
echo "[corners v1] done $(date)"
echo CORNERS_V1_DONE
