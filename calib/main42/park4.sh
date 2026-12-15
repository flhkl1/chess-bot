cd ~/Desktop/chess/chess-bot-long-arm || exit 1
rm -f calib/main42/park4.log
tmux has-session -t main42 2>/dev/null || tmux new-session -d -s main42 -n idle "sleep 86400"
tmux kill-window -t main42:park 2>/dev/null
tmux new-window -t main42 -n park "scripts/long_arm/ik.sh probe --spots '' --fen '8/8/8/8/3p4/8/8/8 w - - 0 1' --execute --slow --no-cameras 2>&1 | grep --line-buffered -v -E 'WARNING:root|goal_pos|^\{|^ +.[a-z_]+.: \{' | tee calib/main42/park4.log; echo EXIT \${PIPESTATUS[0]} >> calib/main42/park4.log; sleep 900"
for i in $(seq 1 120); do grep -q "^EXIT" calib/main42/park4.log 2>/dev/null && break; sleep 1; done
grep -v -E "^/tmp/ik_chess|^ \* |^=====|clearance|servo gains|grasp heights" calib/main42/park4.log | tail -n 6 | cut -c1-170
