cd ~/Desktop/chess/chess-bot-long-arm || exit 1
rm -f calib/main42/probe5.log
tmux kill-window -t main42:probe 2>/dev/null
tmux new-window -t main42 -n probe "PYTHONUNBUFFERED=1 scripts/long_arm/ik.sh probe --spots a1,h1,e5,h8,a8 --fen '8/8/8/8/3p4/8/8/8 w - - 0 1' --execute --slow --no-cameras 2>&1 | grep --line-buffered -v -E 'WARNING:root|goal_pos|^\{|^ +.[a-z_]+.: \{' | tee calib/main42/probe5.log; echo EXIT \${PIPESTATUS[0]} >> calib/main42/probe5.log; sleep 1800"
for i in $(seq 1 280); do grep -q "^EXIT" calib/main42/probe5.log 2>/dev/null && break; sleep 1; done
grep -v -E "^/tmp/ik_chess|^ \* |^=====|clearance|servo gains|grasp heights" calib/main42/probe5.log | grep -i -E "probe|touch|contact|stall|surface|board|mm|abort|error|EXIT" | tail -n 16 | cut -c1-200
