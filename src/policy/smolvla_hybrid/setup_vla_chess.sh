#!/usr/bin/env bash
# usage: bash setup_vla_chess.sh DEST   clones Kripner/vla-chess @ 0990d84 into DEST (if missing) and turns it into our hybrid + extended-arm checkout
set -e
H=$(cd "$(dirname "$0")" && pwd)
DEST=${1:?usage: setup_vla_chess.sh DEST}
[ -d "$DEST/.git" ] || git clone -q https://github.com/Kripner/vla-chess.git "$DEST"
cd "$DEST"
git checkout -q 0990d84
if git apply --reverse --check "$H/vla-chess.patch" 2>/dev/null; then echo "patch already applied"; else git apply "$H/vla-chess.patch"; fi
cp -R "$H/overlay/." .
cp -Rn assets/so101/assets/. assets/so101_ext/assets/
for f in upper_arm under_arm; do cp assets/so101_ext/assets/${f}_so101_ext50.stl assets/so101_ext/assets/${f}_so101_ext50_lp.stl; done
git status --short | head -20
echo "ready: $DEST (run with SO101_ARM=ext)"
