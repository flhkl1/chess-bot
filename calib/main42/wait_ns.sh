cd ~/Desktop/chess/chess-bot-long-arm || exit 1
for i in $(seq 1 1500); do n=0; for g in 170 180 190 200 210 220; do grep -q "^EXIT" calib/main42/dry_ns$g.log 2>/dev/null && n=$((n+1)); done; [ $n -eq 6 ] && break; sleep 1; done
for g in 170 180 190 200 210 220; do f=calib/main42/dry_ns$g.log; echo "== gap $g mm: $(grep -c -i -E 'no plan|cannot|refus|FAILED|no grasp|unreachable|IK fail' $f) failure lines; $(grep -E '^EXIT' $f)"; grep -E -i "no plan|cannot|refus|FAILED|no grasp|unreachable|IK fail|over the cap|summary|robot moves|plies" $f | tail -n 4 | cut -c1-200; done
