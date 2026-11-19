#!/bin/sh
# Wrist-refinement regression for issue #105: N plies of the AZ-SF8 game with --mode wrist --adjust, one job per (scenery, mask, colours).
# usage: vision_regress.sh OUTDIR PLIES   (submits dibs jobs; compare the *_log.json with ik_chess/scripts/vision_summary.py)
OUT=$1; N=${2:-6}; PY=${PY:-python}; mkdir -p "$OUT"
run() {  # name scenery mask colours extra
  [ -n "$ONLY" ] && [ "$3" != "$ONLY" ] && return   # ONLY=bg|legacy: run just one mask
  dibs submit --cpus 1 --mem 1800M --time 15m --name "vr-$1" -o "$OUT/$1.log" -- env VISION_EVAL_JSONL="$OUT/$1.locate.jsonl" IK_SCENERY=$2 VISION_MASK=$3 IK_PIECE_COLOURS="$4" MUJOCO_GL=osmesa \
    $PY ik_chess/scripts/vision_eval.py --pgn ik_chess/games/alphazero_stockfish8_2017_immortal_zugzwang.pgn --max-plies $N --mode wrist --adjust --out-prefix "$OUT/$1" $5 | head -1
}
for sc in 0 1; do for mk in legacy bg auto; do run "s${sc}_${mk}_default" $sc $mk "" ""; done; done
if [ "$N" -gt 6 ]; then
for mk in legacy bg auto; do
  run "s1_${mk}_redblue"   1 $mk "0.85,0.15,0.12;0.12,0.20,0.75" ""
  run "s1_${mk}_greygrey"  1 $mk "0.62,0.62,0.62;0.30,0.30,0.30" ""
  run "s1_${mk}_boxwood"   1 $mk "0.80,0.62,0.36;0.20,0.12,0.08" ""
  run "s0_${mk}_redblue"   0 $mk "0.85,0.15,0.12;0.12,0.20,0.75" ""
  run "s1_${mk}_kripner"   1 $mk "0.93,0.92,0.88;0.12,0.11,0.11" "--piece-set kripner"
done
fi
