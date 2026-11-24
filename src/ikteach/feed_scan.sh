#!/bin/bash
# Scan-on (recovery) games, one at a time, with a STOP RULE: after each game, compute its touch report; if any ply has a non-target piece
# moving more than 0.5 mm, or the log shows a knock, write data/ikteach/SCAN_STOP and quit (bulk games are not affected).
#   CHUNK=chunk08 src/ikteach/feed_scan.sh <game numbers...>     (seed = 200 + game number; polyhaven_staunton, border 0.025, oracle ON, scan ON)
R=$(cd "$(dirname "$0")/../.." && pwd)
PY=${PY:-/home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python}
D=$R/data/ikteach
CH=${CHUNK:-chunk08}
for n in "$@"; do
  g=$(printf "g%03d" "$n")
  out=$(CPUS=2 GL=egl SCAN=1 ORACLE=1 SET=polyhaven_staunton BORDER=0.025 SEED=$((200+n)) MAXPLIES=60 TIME=90m "$R/src/ikteach/submit_chunk.sh" "$CH" "$n")
  id=$(echo "$out" | grep -oE 'Job [0-9]+' | head -1 | awk '{print $2}')
  echo "$(date +%H:%M) scan-on game $g submitted: $out"
  dibs wait "$id" > /dev/null 2>&1
  [ -e "$D/$CH/${g}.trace.npz" ] || { echo "$(date +%H:%M) $g produced no trace (job $id): stopping"; echo "$g no trace" > "$D/SCAN_STOP"; exit 1; }
  tid=$(dibs submit --retry --cpus 1 --mem 3G --time 20m --name "touch-$g" -- "$R/src/ikteach/run_touch.sh" "$D/pin/ik_chess" "$D/$CH" 2>&1 | grep -oE 'Job [0-9]+' | head -1 | awk '{print $2}')
  dibs wait "$tid" > /dev/null 2>&1
  res=$("$PY" - "$D/$CH/$g" <<'PYEOF'
import json, sys
pre = sys.argv[1]
t = json.load(open(pre + "_touch.json"))["plies"]
l = json.load(open(pre + "_log.json"))["plies"]
bad = [p for p, v in t.items() if v["nontarget_max_mm"] > 0.5]
knocks = [x["ply"] for x in l if x.get("knocked")]
cls = {c: sum(1 for v in t.values() for d in v["drag"] if d[2] == c) for c in "abc"}
print(json.dumps(dict(plies=len(l), nontarget_gt_0_5mm=bad, knocks=knocks, drag_classes=cls)))
sys.exit(1 if (bad or knocks) else 0)
PYEOF
)
  rc=$?
  echo "$(date +%H:%M) $g touch/knock check: $res"
  if [ $rc -ne 0 ]; then echo "$g $res" > "$D/SCAN_STOP"; echo "STOP RULE TRIGGERED on $g"; exit 1; fi
done
echo "$(date +%H:%M) scan-on queue finished without triggering the stop rule"
