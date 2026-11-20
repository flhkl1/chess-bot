#!/bin/bash
# Upload every finished per-game export (a ds_<chunk>_<game>_rejected.json marker exists) to Drive, verify with rclone check, and ONLY THEN delete it locally
# (keeps local use of dataset files small). Loops until stopped.
#   [DEST=chess_pi05/ikteach/v1_pin23dd] src/ikteach/ship_exports.sh
R=$(cd "$(dirname "$0")/../.." && pwd)
D=$R/data/ikteach
DEST=${DEST:-chess_pi05/ikteach/v1_pin23dd}
while true; do
  for m in "$D"/ds_*_rejected.json; do
    [ -e "$m" ] || continue
    base=$(basename "$m" _rejected.json)
    if [ -d "$D/$base" ]; then parts="$D/$base"; else parts=$(ls -d "$D/${base}"_p* 2>/dev/null); fi
    [ -n "$parts" ] || continue
    ok=1
    for p in $parts; do
      n=$(basename "$p")
      rclone --drive-shared-with-me copy "$p" "Pathfinder:$DEST/$n" --transfers 4 >/dev/null 2>&1
      rclone --drive-shared-with-me check "$p" "Pathfinder:$DEST/$n" --one-way >/dev/null 2>&1 || ok=0
    done
    if [ $ok = 1 ]; then
      for p in $parts; do \rm -rf "$p"; done
      mv "$m" "$D/shipped_$(basename "$m")"
      echo "$(date +%H:%M) shipped and deleted $base"
    else
      echo "$(date +%H:%M) VERIFY FAILED for $base: kept locally"
    fi
  done
  sleep 120
done
