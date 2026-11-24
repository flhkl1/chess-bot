#!/bin/bash
# wait_complete.sh <next queue dir>: poll the live label_ui /stats; when every item of the served queue is answered, switch to <next queue dir> with serve_queue.sh and exit
# (exit wakes the agent that started it so it can message main). The token fix makes switching safe: pages from before a switch get 409 and image errors until reloaded.
cd "$(dirname "$0")/../../.."
while true; do
  s=$(curl -s localhost:8765/stats) || { sleep 20; continue; }
  t=$(echo "$s" | python3 -c "import json,sys;d=json.load(sys.stdin);print(d['total'])" 2>/dev/null); a=$(echo "$s" | python3 -c "import json,sys;d=json.load(sys.stdin);print(d['answered'])" 2>/dev/null)
  [ -n "$t" ] && [ "$t" -gt 0 ] && [ "$a" = "$t" ] && break
  sleep 20
done
src/pieces/percep_data/serve_queue.sh "$1"; echo "SWITCHED to $1 (previous queue complete: $a of $t)"
