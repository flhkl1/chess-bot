#!/bin/bash
# R3 (ViewCrafter frames) arms. usage: src/pieces/real/run_r3.sh lao_elev|lao_az|full   (repo root; one heavy job at a time)
# needs: data/pieces/real/views/viewcrafter_bulk/p<id>/<target>/{frame_XX.png,labels.json} (pulled from Drive), results/pieces/real/<LAO board>.
PY=/home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python
C=$1
case $C in lao_elev) F="--elev_lt 45"; B=lao_elev;; lao_az) F="--white_half"; B=lao_az;; full) F=""; B=base;; esac
O=results/pieces/real/r3_$C
mkdir -p $O
$PY src/pieces/real/r3_views.py --arm $C --board results/pieces/real/$B/board/board.pt > $O/views.log 2>&1
V=results/pieces/real/r3_${C}_views.json
$PY src/pieces/real/train_real.py --net board --out $O/board --epochs 10 $F --views $V > $O/train_board.log 2>&1
$PY src/pieces/real/train_real.py --net squares --out $O/squares --epochs 20 $F --views $V > $O/train_squares.log 2>&1
$PY src/pieces/eval_chessred.py --board $O/board/board.pt --squares $O/squares/squares.pt --out $O/eval --workers 16 > $O/eval.log 2>&1
echo "r3_$C done $(date)" >> results/pieces/real/runs.done
