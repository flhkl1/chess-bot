#!/bin/bash
cd /home/andrew/berkeley/cs180/final_project/chess-bot-pieces
B=results/pieces/multiset/board_r2/board_last.pt
M=data/pieces/multiset/labels
python3 src/pieces/multiset/make_todo.py r2 r0 r1
for spec in ${SPECS:-"yunker test" "chessflow test" "chessflow validation" "yunker validation" "yunker train" "chessflow train"}; do
  set -- $spec
  [ -f $M/todo_r2_$1_$2.json ] || continue
  THREADS=4 bash src/pieces/multiset/run_label.sh 2 $B $1 $2 0 1 $M/todo_r2_$1_$2.json
done
