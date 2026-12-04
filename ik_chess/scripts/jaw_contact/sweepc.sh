#!/bin/bash
PY=/home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python
cd /home/andrew/berkeley/cs180/final_project/chess-bot-contact-rf/ik_chess/scripts
OUT=~/.cache/claude-scratch/contact/sweep
while IFS='|' read -r label envs; do
  env IK_NOSLIP=5 $envs $PY ${SCRIPT:-close_diag.py} 5 g3 g1 g4 -15 0 1.0 > $OUT/${PFX:-close}_$label.log 2>&1
  echo "$label tb=$(grep -c Traceback $OUT/${PFX:-close}_$label.log)"
done < $1
