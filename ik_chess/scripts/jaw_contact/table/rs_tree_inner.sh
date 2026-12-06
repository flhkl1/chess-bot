#!/bin/bash
# runs INSIDE the shared checkout (cwd = the extracted tree). usage: rs_tree_inner.sh TAG SET TYPE CONTACT MU "HEADINGS"
tag=$1; set=$2; typ=$3; contact=$4; mu=$5; heads=$6
ROOT=$PWD
cd /home/andrew/berkeley/cs180/final_project/chess-bot-contact/ik_chess/scripts/jaw_contact
out=$HOME/.cache/claude-scratch/contact/rstree3_$tag.log; : > $out
for h in $heads; do for d in 0 1; do
  echo "CELL $set $typ $contact mu$mu heading $h dir $d" >> $out
  env JC_ROOT=$ROOT PYTHONDONTWRITEBYTECODE=1 IK_NOSLIP=5 MUJOCO_GL=osmesa PYTHONPATH= /home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python release_stick_trace.py $set $typ $h 0 $contact $mu $d 2>&1 | grep -E "^RS|Traceback|Error" | head -3 | cut -c1-4000 >> $out
done; done
grep -c Traceback $out
