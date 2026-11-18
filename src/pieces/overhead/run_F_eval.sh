#!/bin/bash
# score the F model on every set + Kripner: bash run_F_eval.sh <name> <arch> <ckpt>   (through dibs, GPU ~1G)
cd /home/andrew/berkeley/cs180/final_project/chess-bot-pieces
PY=/home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python
N=$1; ARCH=$2; CK=$3
bash src/pieces/multiset/eval_models.sh $N $ARCH $CK chessred
$PY src/pieces/overhead/score.py --arch $ARCH --ckpt $CK --tag $N
$PY src/pieces/overhead/eval_king.py base t2vit multiset t3r18up r18plain cr3 $N > results/pieces/overhead/eval_king_$N.log 2>&1
