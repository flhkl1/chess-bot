#!/bin/bash
# Keep at most $MAXJOBS game jobs (running + queued) in dibs so other agents always have CPUs; submit the next game of the list whenever a slot frees.
#   CHUNK=chunk07 MAXJOBS=4 CPUS=2 GL=egl SET=polyhaven_staunton BORDER=0.025 src/ikteach/feed_games.sh 19 20 21 ...
# The seed of game n is 100+n (SEED is ignored here); bulk games only (SCAN=0); extra env passes through to submit_chunk.sh.
R=$(cd "$(dirname "$0")/../.." && pwd)
MAXJOBS=${MAXJOBS:-4}
for n in "$@"; do
  while [ "$(dibs queue | grep -E 'ikgame' | grep -cE '(running|queued)')" -ge "$MAXJOBS" ]; do sleep 120; done
  SEED=$((${SEEDBASE:-100}+n)) ORACLE=1 SCAN=0 MAXPLIES=${MAXPLIES:-60} TIME=${TIME:-60m} "$R/src/ikteach/submit_chunk.sh" "${CHUNK:-chunk07}" "$n"
  sleep 20
done
