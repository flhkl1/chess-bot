#!/bin/bash
# Replays the saved game states that once broke, in ONE job (run through dibs before every full-game submit):
#   ply 18 (rook off-centre after O-O), 25 (Black O-O), 41 (king pushed by the castle), 45 (knight at d5), 47 (capture at d5, Bxd5)
# usage (from ik_chess/): dibs submit ... -- bash scripts/regress.sh [PY]    exits 1 if any replayed ply FAILs
PY=${1:-python}
DIR=../results/ik_chess/regress
PGN=games/alphazero_stockfish8_2017_immortal_zugzwang.pgn
rc=0
for spec in "ply18:21" "ply25:28" "ply41:44" "ply45:48" "ply47:50"; do
  name=${spec%%:*}; upto=${spec##*:}
  cp $DIR/$name.state.pkl $DIR/run_$name.state.pkl
  MUJOCO_GL=osmesa $PY scripts/play_game.py --pgn $PGN --arm long --mode wrist --adjust --retries 3 --resume --max-plies $upto \
      --out-prefix $DIR/run_$name --names "AlphaZero,Stockfish 8" --title "AlphaZero - Stockfish 8, 2017" > $DIR/run_$name.log 2>&1
  echo "== $name (to ply $upto)"; grep -E "^[0-9]+ " $DIR/run_$name.log | cut -c1-160
  if grep -qE "^[0-9]+ .* FAIL" $DIR/run_$name.log; then rc=1; echo "REGRESSION in $name"; fi
done
exit $rc
