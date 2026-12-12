#!/bin/bash
# run_bg.sh NAME ARGS...: ./cl.sh ARGS in the background (own session, survives the web shell), log in out/NAME.log, exit code in the
# log's last line. Stop a real run from any shell:  touch ~/Desktop/chess/chess-bot-long-arm/ESTOP  (the arm HOLDS its pose; remove
# the file before the next run).
Y="$HOME/Desktop/chess/yuan-closed-loop"; name="$1"; shift
[ -e "$HOME/Desktop/chess/chess-bot-long-arm/ESTOP" ] && { echo "an ESTOP file exists in the checkout: remove it first"; exit 2; }
cd "$Y" || exit 1
log="$Y/out/$name.log"; : > "$log"
setsid nohup bash -c 'echo "start $(date +%H:%M:%S)"; "$0"/cl.sh "$@" 2>&1 | grep --line-buffered -v -E "amdgpu.ids|ik_chess_meshes"; echo "EXIT ${PIPESTATUS[0]} $(date +%H:%M:%S)"; o=""; p=""; for x in "$@"; do [ "$p" = "--out" ] && o="$x"; p="$x"; done; if [ -n "$o" ]; then echo "--- summary"; cd "$HOME/Desktop/chess/chess-bot-long-arm" && "$HOME/Desktop/chess/chess-bot-ik-real/.venv/bin/python" "$0/summ.py" "$o" "$o/sheet.jpg" 2>&1 | cut -c1-260; echo "SUMMARY DONE"; fi' "$Y" "$@" >> "$log" 2>&1 < /dev/null &
echo "started in the background: $log"
