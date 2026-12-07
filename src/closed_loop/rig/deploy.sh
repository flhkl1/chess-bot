#!/bin/bash
# deploy.sh    copy this checkout's loop into Yuan's folder on the robot PC (Y, default ~/Desktop/chess/yuan-closed-loop): src/closed_loop,
# src/board and the launchers of this folder. The folder's old src is kept as src.before_MMDD_HHMM. Nothing else is touched, no arm, no camera.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd); SRC=$(cd "$HERE/../.." && pwd); Y=${Y:-$HOME/Desktop/chess/yuan-closed-loop}
mkdir -p "$Y/out" "$Y/weights"
[ -d "$Y/src" ] && mv "$Y/src" "$Y/src.before_$(date +%m%d_%H%M%S)"
mkdir -p "$Y/src"
cp -r "$SRC/closed_loop" "$SRC/board" "$Y/src/"
find "$Y/src" -name __pycache__ -prune -exec rm -rf {} +
for f in go.sh cl.sh run_bg.sh summ.py; do cp "$HERE/$f" "$Y/$f"; done
chmod +x "$Y/go.sh" "$Y/cl.sh" "$Y/run_bg.sh"
echo "deployed $(git -C "$SRC" log -1 --format='%h %s' 2>/dev/null | cut -c1-90) -> $Y"
[ -e "$Y/ik_real_long.wristonly.json" ] || echo "MISSING $Y/ik_real_long.wristonly.json: a copy of chess-bot-long-arm/calib/ik_real_long.json without the overhead camera (go.sh's CL_CFG)"
