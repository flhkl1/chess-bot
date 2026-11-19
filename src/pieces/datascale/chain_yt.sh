#!/bin/bash
# after yunker validation: missing ChessFlow train videos, missing Yunker test videos (official rows only)
cd /home/andrew/berkeley/cs180/final_project/chess-bot-datascale
M=/home/andrew/berkeley/cs180/final_project/chess-bot-pieces/data/pieces/multiset
while pgrep -f "datascale/fetch_cro[p].*yunker_all" >/dev/null; do sleep 30; done
python3 src/pieces/datascale/fetch_crop.py --src chessflow --split train --rows $M/rows/chessflow --out $M/crops/chessflow_train_s1 --missing-in $M/crops/chessflow_train_s0 > $M/crops/ds_cf_train.log 2>&1
python3 src/pieces/datascale/fetch_crop.py --src yunker --split test --rows $M/rows/yunker --out $M/crops/yunker_test_s1 --missing-in $M/crops/yunker_test_s0 > $M/crops/ds_yunker_test.log 2>&1
