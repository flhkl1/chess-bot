#!/bin/bash
# go.sh FROM TO NAME [dry]     one pawn, FROM -> TO, with the wrist closed loop. REAL ARM unless the 4th word is "dry" (twin only).
#   SAG=38 SEED=1 (defaults: spring OFF as measured 2026-12-06); spring on: SAG=12 SEED=0.35
#   GBIAS (gripper frame: toward the moving jaw, along the pads, along the approach axis; mm) is the grasp-point correction. The default
#   is the estimate from the recordings of 2026-12-06 and has NOT been run on the arm. That night's runs: BIAS=0,5,-8 GBIAS=0,0,0
#   PPSZ (piece model input size, default 800; that night 1280: blind at the close looks) and PIECE_MM (default 42 as that night; the pawn
#   measures 36-37 mm) have NOT been run on the arm either.
#   PPW = another piece model (a path; default: the runner's weights/piecepose-v1). FEN = the whole position instead of the one pawn
#   (it must hold a black pawn on FROM; for runs with neighbours). NEXT_RUN.md has the order of runs for the next session.
R=~/Desktop/chess/chess-bot-long-arm; Y=~/Desktop/chess/yuan-closed-loop; cd $Y
from=${1:?from}; to=${2:?to}; i=${3:?name}; mode=${4:-real}
fen=$(python3 - "$from" <<'PY'
import sys
sq = sys.argv[1]; f = "abcdefgh".index(sq[0]); r = int(sq[1])
print("/".join(((str(f) if f else "") + "p" + (str(7 - f) if f < 7 else "")) if rank == r else "8" for rank in range(8, 0, -1)) + " w - - 0 1")
PY
)
[ -n "${FEN:-}" ] && fen=$FEN
export CL_CFG=$Y/ik_real_long.wristonly.json
ARGS=(--decisive --a1 dark --fen "$fen" --square $from --to $to --piece-mm ${PIECE_MM:-42} --grasp-mm 16 --radius-mm 6 --pad-radius-mm 7 --close-margin-mm 9 --max-step-mm ${STEP:-45} --max-total-mm ${TOTAL:-60} --no-nadir-look --read-gate-mm 6 --look-retries 2 --few-corners 3 --place-upright 2 --tcp-bias-mm=${BIAS:-0,0,0} --grasp-bias-mm=${GBIAS:--3.9,-6.5,-8.5} --pp-imgsz ${PPSZ:-800} --sag-mm ${SAG:-38} --seed-gain ${SEED:-1} ${PPW:+--pose_weights $PPW})
rm -rf $Y/out/$i $Y/out/$i.log
if [ "$mode" = dry ]; then
  ./cl.sh dry --ideal "${ARGS[@]}" --out $Y/out/$i > $Y/out/$i.log 2>&1; echo "EXIT $? $(date +%H:%M:%S)" >> $Y/out/$i.log
else
  [ -e $R/ESTOP ] && { echo "ESTOP file: not starting"; exit 1; }
  ./run_bg.sh $i pick --execute --i-am-at-the-robot "${ARGS[@]}" --open-deg 18 --close-deg=-7 --out $Y/out/$i
  while ! grep -q "^EXIT" $Y/out/$i.log 2>/dev/null; do sleep 1; done
fi
echo "GO DONE $(date +%H:%M:%S)"
