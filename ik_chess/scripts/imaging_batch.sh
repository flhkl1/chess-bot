#!/bin/zsh
# usage: imaging_batch.sh "arm sq border" "arm sq border" ...  (writes results/ik_chess/imaging_raw/<arm>_<sq>_<border>.json)
export MUJOCO_GL=osmesa
PY=/home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python
O="$(dirname $0)/../../results/ik_chess/imaging_raw"; mkdir -p $O
for c in "$@"; do
  set -- ${=c}
  nice -n 12 $PY "$(dirname $0)/find_imaging_pose.py" $1 $2 $3 2>&1 | tail -1 > $O/$1_$2_$3.json
done
