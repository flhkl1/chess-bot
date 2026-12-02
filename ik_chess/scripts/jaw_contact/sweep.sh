#!/bin/bash
# usage: sweep.sh GROUPFILE ; lines "label|ENV=.. ENV=.."  ; runs both cases at each setting
PY=/home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python
cd /home/andrew/berkeley/cs180/final_project/chess-bot-contact-rf/ik_chess/scripts
OUT=~/.cache/claude-scratch/contact/sweep
mkdir -p $OUT
while IFS='|' read -r label envs; do
  for c in "b5g3g1:5 g3 g1 g4 -15" "b3h6h8:3 h6 h8 h5 0"; do t=${c%%:*}; a=${c#*:}
    env IK_NOSLIP=5 $envs $PY release_diag.py $a 0 1.0 > $OUT/${label}_$t.log 2>&1
    echo "$label $t tb=$(grep -c Traceback $OUT/${label}_$t.log)"
  done
done < $1
