#!/bin/bash
# usage: run_label.sh ROUND BOARD_CKPT SRC SPLIT SHARD NSHARD [ONLY_IDS_JSON]   (one dibs job per shard, 1 CPU)
cd /home/andrew/berkeley/cs180/final_project/chess-bot-pieces
RND=$1; BOARD=$2; SRC=$3; SPLIT=$4; K=$5; N=$6; ONLY=$7
M=data/pieces/multiset
CROPS=$(ls -d $M/crops/${SRC}_${SPLIT}_s* 2>/dev/null | grep -v '\.log$' | tr '\n' ',' | sed 's/,$//')
mkdir -p $M/labels/r$RND
EXTRA=""; [ -n "$ONLY" ] && EXTRA="--only_ids $ONLY"
/home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python src/pieces/multiset/label_frames.py --src $SRC --split $SPLIT --crops $CROPS --rows $M/rows/$SRC --board $BOARD --out $M/labels/r$RND/${SRC}_${SPLIT}_$K.jsonl --shard $K --nshard $N --threads ${THREADS:-1} $EXTRA > $M/labels/r$RND/${SRC}_${SPLIT}_$K.log 2>&1
