#!/bin/bash
# usage: run_round.sh ROUND PREV_ROUND BOARD_CKPT   -- relabels, with BOARD_CKPT, the frames rejected in PREV_ROUND (all fetched splits). Uses 1 process x 4 threads.
cd /home/andrew/berkeley/cs180/final_project/chess-bot-pieces
RND=$1; PREV=$2; BOARD=$3
for spec in "yunker train" "chessflow train" "chessflow test" "chessflow validation" "yunker test" "yunker validation"; do
  set -- $spec
  [ -f data/pieces/multiset/labels/rej_${PREV}_$1_$2.json ] || continue
  THREADS=4 bash src/pieces/multiset/run_label.sh $RND $BOARD $1 $2 0 1 data/pieces/multiset/labels/rej_${PREV}_$1_$2.json
done
