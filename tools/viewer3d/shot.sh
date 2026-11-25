#!/bin/bash
# usage: shot.sh NAME 'HASH' [W H]  -> shots/NAME.png (headless chromium, software GL: never touches the GPU)
cd "$(dirname "$0")"
timeout 120 chromium --headless=new --no-sandbox --disable-gpu --use-angle=swiftshader --enable-unsafe-swiftshader --hide-scrollbars \
  --window-size=${3:-1280},${4:-800} --virtual-time-budget=20000 --screenshot="$PWD/shots/$1.png" "http://127.0.0.1:8765/index.html#$2" 2>&1 | grep -v -E "GL Driver|dbus|ERROR:(gpu|components/viz)" | head -5
