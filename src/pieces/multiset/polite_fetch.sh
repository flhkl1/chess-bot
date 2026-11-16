#!/bin/bash
# Slow, patient re-fetch after YouTube's "sign in to confirm you're not a bot" throttling: one video at a time with the OFFICIAL script, a pause between videos, a long pause
# whenever the bot check appears. No cookies / no login (never use the user's account). Order: yunker test, chessflow train (rest), yunker validation.
cd /home/andrew/berkeley/cs180/final_project/chess-bot-pieces
M=data/pieces/multiset
LOG=$M/crops/polite.log
for spec in "yunker test" "chessflow train" "yunker validation"; do
  SRC=${spec% *}; SPLIT=${spec#* }
  VIDS=$(python3 - <<PY
import json,os
rows=[json.loads(l) for l in open("$M/rows/$SRC/data/$SPLIT.jsonl")]
done=set()
for p in ["$M/crops/${SRC}_${SPLIT}_s0/$SPLIT/metadata.jsonl"]:
    if os.path.exists(p): done={json.loads(l)["video_id"] for l in open(p)}
print(" ".join(sorted({r["video_id"] for r in rows}-done)))
PY
)
  SCRIPT=$M/meta/$([ $SRC = yunker ] && echo yunker-chess/crop_yunker.py || echo chessflow/crop_chessflow.py)
  for v in $VIDS; do
    for attempt in 1 2 3; do
      OUT=$(uv run $SCRIPT --out $M/crops/${SRC}_${SPLIT}_s0 --rows $M/rows/$SRC --split $SPLIT --video=$v 2>&1)
      echo "$(date +%T) $SRC $SPLIT $v attempt $attempt: $(echo "$OUT" | grep -c 'could not download')" >> $LOG
      if echo "$OUT" | grep -q "could not download"; then
        if echo "$OUT" | grep -q "not a bot"; then sleep 1800; else break; fi
      else break; fi
    done
    sleep 60
  done
done
