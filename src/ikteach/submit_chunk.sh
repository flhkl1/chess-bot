#!/bin/bash
# Submit one dibs job per game of a chunk: play with the pinned IK player + recovery perturbations (oracle OFF, wrist perception,
# board scan on). Piece set, border and seeds are a deterministic function of the game number.
#   src/ikteach/submit_chunk.sh <chunk name> <game numbers...>
set -e
R=$(cd "$(dirname "$0")/../.." && pwd)
PIN=$R/data/ikteach/pin
PY=${PY:-/home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python}
CHUNK=$1; shift
SETS=(polyhaven_staunton khronos_abeautifulgame fide_c02 uscf_regulation dgt_plastic_95 triple_weight_375 wood_championship_375 wood_classic_409 club_3in dubrovnik_375 bauhaus_2in wood_war_admiral_44)
BORDERS=(0.015 0.025 0.035 0.051)
mkdir -p "$R/data/ikteach/$CHUNK"
for n in "$@"; do
  g=$(printf "g%03d" "$n")
  set_=${SETS[$((n % ${#SETS[@]}))]}
  border=${BORDERS[$((n % ${#BORDERS[@]}))]}
  dibs submit --cpus 4 --mem 5G --time 25m --name "ikgame-$g" -- env IK_HOLD_ORACLE=0 $PY "$R/src/ikteach/gen_games.py" --pin "$PIN" --perturb-frac 0.2 --perturb-seed "$n" -- \
    --pgn "$R/data/ikteach/plan/games/$g.pgn" --arm long --border "$border" --mode wrist --adjust --boardscan --piece-set "$set_" --seed "$n" \
    --retries 3 --workers 4 --out-prefix "$R/data/ikteach/$CHUNK/$g" | grep -E "Job" || true
done
