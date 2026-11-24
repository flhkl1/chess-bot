#!/bin/bash
# Submit one dibs job per game of a chunk: play with the pinned IK player + recovery perturbations (oracle OFF, wrist perception,
# board scan on). Piece set, border and seeds are a deterministic function of the game number.
#   [ORACLE=1] [SCAN=0] src/ikteach/submit_chunk.sh <chunk name> <game numbers...>
# Bulk episodes: ORACLE=1 (held-piece pose read from the sim: privileged TEACHER information, physics unchanged; the VLA sees images only)
# and SCAN=0. Recovery games: ORACLE=1 SCAN=1 (the board scan re-centres what the perturbations displace).
set -e
R=$(cd "$(dirname "$0")/../.." && pwd)
PIN=${PINDIR:-$R/data/ikteach/pin}
PY=${PY:-/home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python}
CHUNK=$1; shift
ORACLE=${ORACLE:-1}; SCAN=${SCAN:-0}
GL=${GL:-osmesa}; [ -e "$R/data/ikteach/NO_GPU_GAMES" ] && GL=osmesa      # the GPU is the export bottleneck: games render on the CPU while this file exists
VRAMFLAG=""; [ "$GL" = "egl" ] && VRAMFLAG="--vram 800M"
SCANFLAG=""; [ "$SCAN" = "1" ] && SCANFLAG="--boardscan"
SETS=(polyhaven_staunton khronos_abeautifulgame fide_c02 uscf_regulation dgt_plastic_95 triple_weight_375 wood_championship_375 wood_classic_409 club_3in dubrovnik_375 bauhaus_2in wood_war_admiral_44)
BORDERS=(0.015 0.025 0.035 0.051)
mkdir -p "$R/data/ikteach/$CHUNK"
for n in "$@"; do
  g=$(printf "g%03d" "$n")
  set_=${SET:-${SETS[$((n % ${#SETS[@]}))]}}            # SET / BORDER / SEED / MAXPLIES override the per-game cycle
  border=${BORDER:-${BORDERS[$((n % ${#BORDERS[@]}))]}}
  seed=${SEED:-$n}
  maxp=${MAXPLIES:-999}
  pfx="$R/data/ikteach/$CHUNK/$g"
  # play the game, then audit its trace with the pinned arbiter (violations per ply feed the exporter's accept filter)
  dibs submit ${REPLACE:+--replace $REPLACE} ${PRIORITY:+-p $PRIORITY} --cpus ${CPUS:-4} --mem ${MEM:-2G} $VRAMFLAG --time ${TIME:-25m} --name "ikgame-$g" -- bash -c "set -e; export MUJOCO_GL=$GL IK_HOLD_ORACLE=$ORACLE IK_JAW_MU=${JAWMU:-0.3} IK_NOSLIP=${NOSLIP:-0} IK_WRIST_HW=${WRISTHW:-0}; cd $PIN/ik_chess; \
    $PY $R/src/ikteach/gen_games.py --pin $PIN --perturb-frac ${PERTURB:-0.2} --perturb-seed $n -- \
      --pgn $R/data/ikteach/plan/games/$g.pgn --arm long --border $border --mode wrist --adjust $SCANFLAG --piece-set $set_ --seed $seed --max-plies $maxp \
      --retries 3 --workers ${CPUS:-4} --out-prefix $pfx; \
    $PY -m ik_chess.arbiter $pfx.trace.npz --log ${pfx}_log.json --json > ${pfx}_arbiter.raw || true; \
    $PY -c \"import json,sys; d=json.loads(open('${pfx}_arbiter.raw').read().strip().splitlines()[-1]); json.dump(dict(violations=d['violations'], info=d['info']), open('${pfx}_arbiter.json','w'))\"" | grep -E "Job" || true
done
