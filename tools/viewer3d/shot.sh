#!/bin/bash
# usage: shot.sh NAME 'HASH' [W H]  -> shots/NAME.png (headless chromium, software GL: never touches the GPU). Retries: a run right after another sometimes fails to fetch.
cd "$(dirname "$0")"
for try in 1 2 3 4; do
  sleep 3
  timeout 120 chromium --headless=new --no-sandbox --disable-gpu --use-angle=swiftshader --enable-unsafe-swiftshader --hide-scrollbars --user-data-dir="$HOME/chromeprof_viewer3d_$$" \
    --window-size=${3:-1280},${4:-800} --virtual-time-budget=20000 --screenshot="$PWD/shots/$1.png" "http://127.0.0.1:8765/index.html#$2" >/dev/null 2>&1
  rm -rf "$HOME/chromeprof_viewer3d_$$"
  [ "$(stat -c %s "shots/$1.png" 2>/dev/null || echo 0)" -gt 40000 ] && { echo "shots/$1.png ok (try $try)"; exit 0; }
done
echo "shots/$1.png FAILED"; exit 1
