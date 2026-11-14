#!/bin/bash
# Real-only baselines. usage: src/pieces/real/run_real.sh base|lao_elev|lao_az  (from the repo root; one heavy job at a time)
PY=/home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python
C=$1
case $C in
  base) F="";;
  lao_elev) F="--elev_lt 45";;
  lao_az) F="--white_half";;
esac
O=results/pieces/real/$C
mkdir -p $O
$PY src/pieces/real/train_real.py --net board --out $O/board --epochs 20 $F > $O/train_board.log 2>&1
$PY src/pieces/real/train_real.py --net squares --out $O/squares --epochs 40 $F > $O/train_squares.log 2>&1
$PY src/pieces/eval_chessred.py --board $O/board/board.pt --squares $O/squares/squares.pt --out $O/eval --workers 16 > $O/eval.log 2>&1
echo "$C done $(date)" >> results/pieces/real/runs.done
