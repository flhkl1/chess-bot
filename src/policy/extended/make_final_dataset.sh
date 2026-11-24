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
SPLIT=${SPLIT:-3}      # jobs per border: shorter jobs (est ~40 min) get through dibs' shortest-first queue sooner than one 2 h job
NPART=$(( (N + SPLIT - 1) / SPLIT ))
for B in 15 25 35 51; do
  T="$WORK/b$B"; rm -rf "$T"; cp -r "$V" "$T"; rm -rf "$T/__pycache__"
  $PY "$ROOT/src/policy/extended/apply_extended_arm.py" "$T" --arm long --cell-mm 57 --border-mm $B --smooth \
      --overhead-json "$ROOT/results/pi05_extended/overhead_long_57_b$B.json"
  for K in $(seq 0 $((SPLIT - 1))); do
    PART="${NAME}_b${B}_p$K"
    # distinct seeds per border and part (different move chains); 2 workers + the main process: ~3 GB peak (5 workers peaked at 4.6 GB, job 438)
    dibs submit --cpus "${CPUS:-3}" --mem "${MEM:-3500M}" --time "${TIME:-45m}" --name "long57-b${B}p$K" -o "$WORK/collect_b${B}_p$K.log" -- \
       bash -c "cd '$T' && HF_LEROBOT_HOME='$OUT' MUJOCO_GL=egl PYTHONPATH=. '$PY' '$ROOT/src/policy/collect_mac.py' $PART --n $NPART --seed $((SEED + B + 1000 * K)) --style $STYLE --workers ${WORKERS:-2}"
    PARTS+=("$OUT/local/$PART")
  done
done
echo "after all dibs jobs finish:  $PY $ROOT/src/policy/extended/merge_datasets.py --out $OUT/local/$NAME ${PARTS[*]}"
