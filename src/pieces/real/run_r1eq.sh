#!/bin/bash
# R1-equal arms (same source photos / trajectories as R3). usage: run_r1eq.sh lao_elev|lao_az|full
PY=/home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python
C=$1
case $C in lao_elev) F="--elev_lt 45"; B=lao_elev;; lao_az) F="--white_half"; B=lao_az;; full) F=""; B=base;; esac
O=results/pieces/real/r1eq_$C
mkdir -p $O
$PY src/pieces/real/r1_equal_views.py --arm $C --board results/pieces/real/$B/board/board.pt > $O/views.log 2>&1
V=results/pieces/real/r1eq_${C}_views.json
$PY src/pieces/real/train_real.py --net board --out $O/board --epochs 10 $F --views $V > $O/train_board.log 2>&1
$PY src/pieces/real/train_real.py --net squares --out $O/squares --epochs 20 $F --views $V > $O/train_squares.log 2>&1
$PY src/pieces/eval_chessred.py --board $O/board/board.pt --squares $O/squares/squares.pt --out $O/eval --workers 16 > $O/eval.log 2>&1
echo "r1eq_$C done $(date)" >> results/pieces/real/runs.done
