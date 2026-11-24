#!/bin/bash
# Run touch_games.py over every game trace in the given chunk dirs with the given ik_chess root.
#   src/ikteach/run_touch.sh <ik_chess dir> <chunk dir> [<chunk dir> ...]
PY=${PY:-/home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python}
R=$(cd "$(dirname "$0")/../.." && pwd)
IK=$1; shift
P=()
for d in "$@"; do for f in "$d"/*.trace.npz; do [ -e "$f" ] && P+=("${f%.trace.npz}"); done; done
exec "$PY" "$R/src/ikteach/touch_games.py" --ik-root "$IK" --prefix "${P[@]}"
