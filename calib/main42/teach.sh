cd ~/Desktop/chess/chess-bot-long-arm || exit 1
for i in $(seq 1 90); do pgrep -f "[r]un.py tour" >/dev/null || break; sleep 1; done
pgrep -f "[r]un.py tour" >/dev/null && { echo "the tour is still running: not teaching"; exit 1; }
tail -n 2 calib/main42/tour2.log | cut -c1-160
rm -f calib/main42/teach.log
tmux kill-window -t main42:teach 2>/dev/null
tmux new-window -t main42 -n teach "bash calib/main42/tour_run.sh calib/main42/teach.log --teach e4"
for i in $(seq 1 90); do grep -q "^EXIT" calib/main42/teach.log 2>/dev/null && break; sleep 1; done
grep -v -E "^/tmp/ik_chess|^ \* |^=====|clearance|servo gains" calib/main42/teach.log | tail -n 8 | cut -c1-200
