#!/usr/bin/env bash
# Zip the sim demos for Google Drive (alternative to upload_dataset.sh). The zip holds the dataset's
# contents (meta/, data/, videos/) at its top level; put it at My Drive/chess_pi05/king_reach.zip.
set -euo pipefail
NAME=${1:-king_reach}
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
if pgrep -f "collect.*$NAME" >/dev/null; then
  echo "demo collection for $NAME is still running; zip it after it prints 'done in ...'"; exit 1
fi
cd "$ROOT/data/lerobot/local/$NAME"
rm -f "$ROOT/data/$NAME.zip"
zip -q -r -0 "$ROOT/data/$NAME.zip" .   # videos are already compressed
ls -lh "$ROOT/data/$NAME.zip"
# our code for the moved-board evals (the GitHub repo is private, so Colab gets it from Drive too)
git -C "$ROOT" archive --format=zip -o "$ROOT/data/chess-bot.zip" HEAD
ls -lh "$ROOT/data/chess-bot.zip"
echo "upload both zips to My Drive/chess_pi05/"
