#!/bin/sh
# usage: tools/label_ui/run.sh [queue.jsonl] [answers.jsonl]
cd "$(dirname "$0")/../.." || exit 1
Q=${1:-data/harvest/queue/queue.jsonl}
A=${2:-data/harvest/queue/answers.jsonl}
PY=${PYTHON:-/home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python}
exec "$PY" tools/label_ui/server.py "$Q" "$A"
