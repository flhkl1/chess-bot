#!/bin/bash
# ONE process for the whole soft-jaw half of the #368 coverage table (replaces 37 dibs jobs). Run from the root of a checkout of this branch.
# usage: rs_soft_all.sh SOFT_TREE OUT_DIR     SOFT_TREE = a checkout of integ's soft baseline (git rev e3f1c84a, ref refs/integ/soft-e3f1c84a) with ik_chess/, src/robot, calib/*.json, hardware/so101_extended_print/{tools,*.json,stl/springs}
# writes OUT_DIR/rstree3_bs_<set>_<type>.log (the names table.py reads); then: D=OUT_DIR python3 table/table.py after pointing table.py's D at OUT_DIR.
SOFT=$(realpath "$1"); OUT=$(realpath -m "$2"); mkdir -p "$OUT"
cd "$(dirname "$0")/.."
for s in club_3in fide_c02 kripner polyhaven_staunton uscf_regulation wood_war_admiral_44 measured; do
  for t in king queen rook bishop knight pawn; do
    [ "$s" = measured ] && [ "$t" != pawn ] && continue
    out=$OUT/rstree3_bs_${s}_$t.log; : > "$out"
    for h in 30 90 150 210 270 330; do for d in 0 1; do
      echo "CELL $s $t soft mu0.3 heading $h dir $d" >> "$out"
      env JC_ROOT=$SOFT PYTHONDONTWRITEBYTECODE=1 IK_NOSLIP=5 MUJOCO_GL=osmesa PYTHONPATH= python release_stick_trace.py $s $t $h 0 soft 0.3 $d 2>&1 | grep -E "^RS|Traceback|Error" | head -3 | cut -c1-4000 >> "$out"
    done; done
  done
done
