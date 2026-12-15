#!/bin/bash
# game.sh NAME [dry] [play_loop.py options]    a whole game with the wrist closed loop (src/closed_loop/play_loop.py: read its header).
#                                              REAL ARM unless the 2nd word is "dry" (twin only, every look ideal). NOT run on the arm.
#   GAME (default WorldChamp1963#22, the game of the open-loop runs of 2026-12-07). WHITE=hand (default): the person plays White, the
#   arm Black. WHITE=arm: the arm plays both sides.
#   MOVES="e7e5,g8f6" [FEN=...] instead of a game: the arm makes each listed move in turn (any piece; FEN default: the start position).
#   It runs in the FOREGROUND and asks on stdin: Enter = done / made by hand, r = again with the arm, q = stop. Unattended: `< FIFO`.
#   Log out/NAME.log; frames, looks.jsonl and play_loop.json (one row per move) in out/NAME/.
#   The runner's config is used AS IT IS: the overhead camera reads the board after every move, so nothing else may hold the cameras.
#   SAG, SEED, BIAS, GBIAS, PRIOR, PPW as in go.sh. The piece table is in play_loop.py (PIECES); --pieces FILE replaces rows.
R=~/Desktop/chess/chess-bot-long-arm; Y=~/Desktop/chess/yuan-closed-loop; cd $Y
i=${1:?name}; shift; mode=real; [ "${1:-}" = dry ] && { mode=dry; shift; }
if [ -n "${MOVES:-}" ]; then SRC=(--moves "$MOVES" ${FEN:+--fen "$FEN"}); else SRC=(--game "${GAME:-WorldChamp1963#22}"); [ "${WHITE:-hand}" = hand ] && SRC+=(--human-white); fi
ARGS=("${SRC[@]}" --tcp-bias-mm=${BIAS:-0,0,0} --grasp-bias-mm=${GBIAS:--3.9,-6.5,-8.5} --sag-mm ${SAG:-0} --seed-gain ${SEED:-0} --prior-corners ${PRIOR:-1} ${PPW:+--pose_weights $PPW} --out $Y/out/$i "$@")
rm -rf $Y/out/$i $Y/out/$i.log
if [ "$mode" = dry ]; then
  CL_MAIN=play_loop.py ./cl.sh dry --ideal "${ARGS[@]}" < /dev/null 2>&1 | grep --line-buffered -v -E "amdgpu.ids|ik_chess_meshes" | tee $Y/out/$i.log
else
  [ -e $R/ESTOP ] && { echo "ESTOP file: not starting"; exit 1; }
  CL_MAIN=play_loop.py ./cl.sh play --execute --i-am-at-the-robot "${ARGS[@]}" 2>&1 | grep --line-buffered -v -E "amdgpu.ids|ik_chess_meshes" | tee $Y/out/$i.log
fi
echo "GAME DONE $(date +%H:%M:%S)"
