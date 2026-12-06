cd ~/Desktop/chess/chess-bot-long-arm || exit 1
for i in $(seq 1 60); do pgrep -x cheese >/dev/null && break; sleep 1; done
pgrep -x cheese >/dev/null || { echo "cheese never started: NOT moving" > calib/main42/wb.log; exit 0; }
for i in $(seq 1 1200); do pgrep -x cheese >/dev/null || break; sleep 1; done
pgrep -x cheese >/dev/null && { echo "cheese still open after 20 min: NOT moving" > calib/main42/wb.log; exit 0; }
echo "closed by the user at $(date +%H:%M:%S)" > calib/main42/live.done
sleep 2
exec bash calib/main42/chain_wb.sh
