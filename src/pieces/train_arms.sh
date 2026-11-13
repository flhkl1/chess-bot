#!/bin/bash
# Train and evaluate each experiment arm sequentially (run from the repo root, after the renders are done).
# usage: src/pieces/train_arms.sh A0 A1 A2
PY=/home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python
P=data/pieces/synth
for ARM in "$@"; do
  Q=data/pieces/synth_$ARM
  $PY src/pieces/train_squares.py --roots $P/part0 $P/part1 $P/part2 $P/part3 $Q/part0 $Q/part1 $Q/part2 $Q/part3 \
      --out results/pieces/arm_$ARM --epochs 12 --workers 14 > data/pieces/train_arm_$ARM.log 2>&1
  $PY src/pieces/eval_chessred.py --board results/pieces/board/board.pt --squares results/pieces/arm_$ARM/squares.pt \
      --out results/pieces/eval_$ARM --workers 16 > data/pieces/eval_arm_$ARM.log 2>&1
  echo "$ARM trained+evaluated $(date)" >> data/pieces/train_arms.done
done
