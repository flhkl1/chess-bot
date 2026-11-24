#!/bin/bash
# Extract an ik-chess commit as a separate pinned copy and check that the generation wrapper still fits it.
#   src/ikteach/repin.sh <sha> [pin dir name, default pin3]      (ik-chess worktree: chess-bot-ik, read-only)
set -e
R=$(cd "$(dirname "$0")/../.." && pwd)
IKREPO=${IKREPO:-/home/andrew/berkeley/cs180/final_project/chess-bot-ik}
PY=${PY:-/home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python}
SHA=$(git -C "$IKREPO" rev-parse "$1")
NAME=${2:-pin3}
DEST=$R/data/ikteach/$NAME
[ -e "$DEST" ] && { echo "$DEST exists"; exit 1; }
mkdir -p "$DEST"
git -C "$IKREPO" archive "$SHA" ik_chess src hardware | tar -x -C "$DEST"
echo "$SHA" > "$DEST/PIN_COMMIT.txt"
grep -n "IK_JAW_MU" "$DEST/ik_chess/ik_chess/scene.py" | head -2 || echo "WARNING: no native IK_JAW_MU in scene.py"
MUJOCO_GL=osmesa "$PY" "$R/src/ikteach/check_wrapper.py" --pin "$DEST"
echo "pinned $SHA at $DEST"
