#!/bin/bash
# usage: [PORT=8765] shot.sh NAME 'HASH' [W H]  -> shots/NAME.png (headless chromium, software GL: never touches the GPU).
# Retries while the page logs a load error ("Failed to fetch" happens intermittently when runs follow each other).
cd "$(dirname "$0")"
for try in 1 2 3 4 5; do
  sleep 3
  log=$(timeout 120 chromium --headless=new --no-sandbox --disable-gpu --use-angle=swiftshader --enable-unsafe-swiftshader --hide-scrollbars --user-data-dir="$HOME/chromeprof_viewer3d_$$" \
    --enable-logging=stderr --v=0 --window-size=${3:-1280},${4:-800} --virtual-time-budget=20000 --screenshot="$PWD/shots/$1.png" "http://127.0.0.1:${PORT:-8765}/index.html#$2" 2>&1)
  rm -rf "$HOME/chromeprof_viewer3d_$$"
  if ! echo "$log" | grep -q -E "Failed to fetch|UNHANDLED|CONSOLE.*(ERR|Error)"; then echo "shots/$1.png ok (try $try)"; exit 0; fi
done
echo "shots/$1.png FAILED"; echo "$log" | grep -E "CONSOLE" | head -3; exit 1
