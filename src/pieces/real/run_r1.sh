#!/bin/bash
# R1 (homography views) arms. usage: src/pieces/real/run_r1.sh lao_elev|lao_az|full   (repo root; one heavy job at a time)
PY=/home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python
C=$1
case $C in lao_elev) F="--elev_lt 45";; lao_az) F="--white_half";; full) F="";; esac
O=results/pieces/real/r1_$C
mkdir -p $O
V=results/pieces/real/r1_${C}_views.json
$PY src/pieces/real/train_real.py --net board --out $O/board --epochs 10 $F --views $V > $O/train_board.log 2>&1
$PY src/pieces/real/train_real.py --net squares --out $O/squares --epochs 20 $F --views $V > $O/train_squares.log 2>&1
$PY src/pieces/eval_chessred.py --board $O/board/board.pt --squares $O/squares/squares.pt --out $O/eval --workers 16 > $O/eval.log 2>&1
echo "r1_$C done $(date)" >> results/pieces/real/runs.done
