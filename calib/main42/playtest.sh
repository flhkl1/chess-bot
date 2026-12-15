cd ~/Desktop/chess/chess-bot-long-arm || exit 1
rm -f calib/main42/playtest2.log
tmux kill-window -t main42:play 2>/dev/null
tmux new-window -t main42 -n play "scripts/long_arm/ik.sh hover-test --squares d4,e4,d4 --height 0.015 --empty-board --execute --slow 2>&1 | grep --line-buffered -v -E 'WARNING:root|goal_pos|^\{|^ +.[a-z_]+.: \{' | tee calib/main42/playtest2.log; echo EXIT \${PIPESTATUS[0]} >> calib/main42/playtest2.log; sleep 900"
for i in $(seq 1 200); do grep -q "^EXIT" calib/main42/playtest2.log 2>/dev/null && break; sleep 1; done
grep -v -E "^/tmp/ik_chess|^ \* |^=====|clearance|servo gains|grasp heights" calib/main42/playtest2.log | tail -n 8 | cut -c1-170
