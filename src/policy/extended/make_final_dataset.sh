#!/usr/bin/env bash
# Final long-arm dataset: one sim per border level (patched vla-chess tree, its own overhead pose), N demos each under dibs, then merged.
#   bash src/policy/extended/make_final_dataset.sh [N_per_border=130] [out_name=king_reach_long57]
# Needs: results/pi05_extended/overhead_long_57_b{15,25,35,51}.json (place_overhead.py), the vla-chess checkout, the repo venv.
set -euo pipefail
N=${1:-130}; NAME=${2:-king_reach_long57}; STYLE=${STYLE:-expert}   # the smooth deterministic expert (--smooth); ~75% strict-good, so 130 demos give ~100 per border
ROOT="$(cd "$(dirname "$0")/../../.." && pwd)"
V=${VLA_CHESS:-/home/andrew/berkeley/cs180/final_project/chess-bot/third_party/vla-chess}
PY=${PY:-/home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python}
WORK=${WORK:-$ROOT/data/final_trees}; OUT=${OUT:-$ROOT/data/lerobot}
mkdir -p "$WORK" "$OUT"
SEED=7000; PARTS=()
for B in 15 25 35 51; do
  T="$WORK/b$B"; rm -rf "$T"; cp -r "$V" "$T"; rm -rf "$T/__pycache__"
  $PY "$ROOT/src/policy/extended/apply_extended_arm.py" "$T" --arm long --cell-mm 57 --border-mm $B --smooth \
      --overhead-json "$ROOT/results/pi05_extended/overhead_long_57_b$B.json"
  PART="${NAME}_b$B"
  # distinct seeds per border (different move chains); 3 workers, ~5 GB
  dibs submit --cpus 4 --mem 6G --time 50m --name "long57-b$B" -o "$WORK/collect_b$B.log" -- \
     bash -c "cd '$T' && HF_LEROBOT_HOME='$OUT' MUJOCO_GL=egl PYTHONPATH=. '$PY' '$ROOT/src/policy/collect_mac.py' $PART --n $N --seed $((SEED + B)) --style $STYLE --workers 3"
  PARTS+=("$OUT/local/$PART")
done
echo "after the four dibs jobs finish:  $PY $ROOT/src/policy/extended/merge_datasets.py --out $OUT/local/$NAME ${PARTS[*]}"
