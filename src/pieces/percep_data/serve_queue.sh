#!/bin/bash
# serve_queue.sh <queue dir under data/harvest/>: stop whatever serves :8765 and serve <dir>/queue.jsonl with answers in <dir>/answers.jsonl.
# Restart-safe: the server reloads answers.jsonl and opens at the first unanswered item; answers files are append-only and never touched here.
set -e
cd "$(dirname "$0")/../../.."
D=data/harvest/$1
[ -f "$D/queue.jsonl" ] || { echo "no $D/queue.jsonl"; exit 1; }
fuser -k 8765/tcp 2>/dev/null || true
sleep 1
nohup tools/label_ui/run.sh "$D/queue.jsonl" "$D/answers.jsonl" > "$HOME/.cache/claude-scratch/percep-data/label_ui_$1.log" 2>&1 &
sleep 3; curl -s localhost:8765/stats
