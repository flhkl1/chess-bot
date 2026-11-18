#!/bin/bash
# 6 parallel range-reading shards of the remote ChessReD zip (resumable)
cd /home/andrew/berkeley/cs180/final_project/chess-bot-datascale
D=/home/andrew/berkeley/cs180/final_project/chess-bot-pieces; M=$D/data/pieces/multiset
for k in 0 1 2 3 4 5; do
  setsid nohup nice $D/../chess-bot/.venv/bin/python src/pieces/datascale/chessred_full.py --ann $D/data/pieces/dl/annotations.json --rows $M/rows/chessred_full --out $M/crops/chessred_full_all --shard $k --nshard 6 > $M/crops/ds_chessred_$k.log 2>&1 < /dev/null &
  sleep 1
done
