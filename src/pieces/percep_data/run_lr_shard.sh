#!/bin/bash
# run_lr_shard.sh <out> <dslist> <shard> <nshards>: one fresh capped process per dataset, so decoder/HF memory never accumulates.
OUT=$1; LIST=$2; SH=$3; N=$4; PY=/home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python
i=0
while read -r ds; do
  [ -z "$ds" ] && continue
  if [ $((i % N)) -eq "$SH" ]; then
    echo "$ds" > "$OUT/.ds_$SH.txt"
    systemd-run --user --scope -q -p MemoryMax=700M -- $PY "$(dirname "$0")/fetch_lerobot.py" "$OUT" "$OUT/.ds_$SH.txt" --n-episodes 3 --shard 0/1 2>&1 | grep -E "^(done|ERR)"
  fi
  i=$((i+1))
done < "$LIST"
