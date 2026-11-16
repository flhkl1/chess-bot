#!/bin/bash
# usage: run_shard.sh SRC(yunker|chessflow) SPLIT K N   -- crops the k-th of n video shards with the OFFICIAL script (unchanged) on the filtered rows; two passes (the second retries failures)
cd /home/andrew/berkeley/cs180/final_project/chess-bot-pieces
SRC=$1; SPLIT=$2; K=$3; N=$4
M=data/pieces/multiset
VIDS=$(python3 - <<PY
import json
v=sorted({json.loads(l)["video_id"] for l in open("$M/rows/$SRC/data/$SPLIT.jsonl")})
print(" ".join(x for i,x in enumerate(v) if i%$N==$K))
PY
)
ARGS=""; for v in $VIDS; do ARGS="$ARGS --video=$v"; done
for pass in 1 2; do
  uv run $M/meta/$( [ $SRC = yunker ] && echo yunker-chess/crop_yunker.py || echo chessflow/crop_chessflow.py ) --out $M/crops/${SRC}_${SPLIT}_s$K --rows $M/rows/$SRC --split $SPLIT $ARGS >> $M/crops/${SRC}_${SPLIT}_s$K.log 2>&1
  sleep 20
done
