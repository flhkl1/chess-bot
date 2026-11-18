#!/bin/bash
# Evaluate finished T2/T3 models: ChessReD test (GT corners, per-angle report) + Fenit. usage: run_eval_all.sh name:arch:dir [...]; dir = results/pieces/real/stress/t2/<name>_<cond>
PY=/home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python
for spec in "$@"; do
  IFS=: read N ARCH O <<< "$spec"
  $PY src/pieces/real/stress/eval_crops.py --arch $ARCH --ckpt $O/squares/squares.pt --out $O/eval > $O/eval.log 2>&1
  $PY src/pieces/real/real_report.py $O/report.json $N=$O/eval > $O/report.md 2>&1
  case $O in *full) $PY src/pieces/real/stress/fenit_score.py --arch $ARCH --ckpt $O/squares/squares.pt --tag $N > $O/fenit.log 2>&1;; esac
done
echo "eval done $(date)" >> results/pieces/real/stress/t2_runs.done
