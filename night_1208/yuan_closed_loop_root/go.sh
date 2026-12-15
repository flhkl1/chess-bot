#!/bin/bash
# go.sh FROM TO NAME [dry]     one piece (a pawn unless PIECE says otherwise), FROM -> TO, with the wrist closed loop.
#                              REAL ARM unless the 4th word is "dry" (twin only).
#   PIECE = p r n b q k (a capital for a white piece; default p). Each type has its own row in the table below: the piece's height, the
#   TCP height of the grasp, the radius there, the widest radius under the pads, the jaw's closing command. Only the pawn's row has run
#   on the arm. The others are for the wooden set on the 42 mm board and are NOT run on the arm with this loop: rook, knight and bishop
#   from the open-loop test of 2026-12-07 (heights: the larger of two estimates), queen and king from the runner's measurement and
#   grasps of that night (calib/piece_profiles_long.json on jack/overnight-1207). The same table is in play_loop.py (PIECES).
#   Override one value with PIECE_MM, GRASP_MM, RADIUS_MM, PAD_MM, CLOSE.
#   PRIOR (default 1): a look that pairs only 3 to 5 board corners fits the pose with the prediction as a prior (the place on b7 of
#   2026-12-06 lost three looks to this). 2: also the first look of a run, for a crowded board. 0: off, as run that night. NOT run on the arm.
#   SAG=0 SEED=0 (defaults since 2026-12-07: the rig's calibration was redone under power and holds the sag at e5's reach; the first look
#   starts from FK and tries the droop gains only when FK finds no pose). NOT run on the arm with these. Before that calibration:
#   spring on SAG=12 SEED=0.35, spring off SAG=38 SEED=1 (as run 2026-12-06).
#   GBIAS (gripper frame: toward the moving jaw, along the pads, along the approach axis; mm) is the grasp-point correction. The default
#   is the estimate from the recordings of 2026-12-06 and has NOT been run on the arm. That night's runs: BIAS=0,5,-8 GBIAS=0,0,0
#   PPSZ (piece model input size, default 800; that night 1280: blind at the close looks) and PIECE_MM (default 42 as that night; the pawn
#   measures 36-37 mm) have NOT been run on the arm either.
#   PPW = another piece model (a path; default: the runner's weights/piecepose-v1). FEN = the whole position instead of the one piece
#   (it must hold the piece on FROM; for runs with neighbours). NEXT_RUN.md has the order of runs for the next session.
R=~/Desktop/chess/chess-bot-long-arm; Y=~/Desktop/chess/yuan-closed-loop; cd $Y
from=${1:?from}; to=${2:?to}; i=${3:?name}; mode=${4:-real}
piece=${PIECE:-p}
case $(echo "$piece" | tr A-Z a-z) in      # height, grasp height, radius at the grasp, widest radius under the pads (mm), jaw close (deg)
  p) H=42; G=16;   RG=6;   RP=7;    CL=-7 ;;   # as run on the arm 2026-12-06: 14 of 14 held, the jaw stops at -2.8 to -4.2 deg
  r) H=48; G=20;   RG=6.5; RP=9;    CL=-6 ;;   # the height the open-loop test held it at (jaw -1.8 deg)
  n) H=53; G=17.5; RG=9.5; RP=12.5; CL=-2 ;;   # the same (jaw +2.4 deg)
  b) H=62; G=22.5; RG=6.5; RP=9;    CL=-6 ;;   # the same (jaw -1.8 deg): the pads on the collar ring
  q) H=81; G=52.5; RG=6.9; RP=9.2;  CL=-3 ;;   # 81 mm by the runner's overhead camera, 12-07; its planner held it at 52.5 mm that night (lower, it swung in the jaws)
  k) H=73; G=55;   RG=8;   RP=8.8;  CL=-3 ;;   # 73 mm, the same source; held at 55 mm
  *) echo "PIECE must be one of p r n b q k (or a capital)"; exit 1 ;;
esac
fen=$(python3 - "$from" "$piece" <<'PY'
import sys
sq = sys.argv[1]; f = "abcdefgh".index(sq[0]); r = int(sq[1])
print("/".join(((str(f) if f else "") + sys.argv[2] + (str(7 - f) if f < 7 else "")) if rank == r else "8" for rank in range(8, 0, -1)) + " w - - 0 1")
PY
)
[ -n "${FEN:-}" ] && fen=$FEN
if [ -z "${CL_CFG:-}" ]; then      # the runner's config AS IT IS NOW, without the two cameras the loop does not use. Written at every run: a
  export CL_CFG=$Y/ik_real_long.wristonly.json     # copy kept from an earlier day missed a day of the runner's changes (2026-12-07)
  python3 - "$R/calib/ik_real_long.json" "$CL_CFG" <<'PY' || { echo "could not write $CL_CFG"; exit 1; }
import json, sys
c = json.load(open(sys.argv[1])); c["cam_overhead"] = None; c["cam_diagonal"] = None
json.dump(c, open(sys.argv[2], "w"), indent=1)
PY
fi
ARGS=(--decisive --a1 dark --fen "$fen" --square $from --to $to --piece-mm ${PIECE_MM:-$H} --grasp-mm ${GRASP_MM:-$G} --radius-mm ${RADIUS_MM:-$RG} --pad-radius-mm ${PAD_MM:-$RP} --close-margin-mm 9 --max-step-mm ${STEP:-45} --max-total-mm ${TOTAL:-60} --no-nadir-look --read-gate-mm 6 --look-retries 2 --few-corners 3 --prior-corners ${PRIOR:-1} --place-upright 2 --tcp-bias-mm=${BIAS:-0,0,0} --grasp-bias-mm=${GBIAS:--3.9,-6.5,-8.5} --pp-imgsz ${PPSZ:-800} --sag-mm ${SAG:-0} --seed-gain ${SEED:-0} --seed-retry ${PPW:+--pose_weights $PPW})
rm -rf $Y/out/$i $Y/out/$i.log
if [ "$mode" = dry ]; then
  ./cl.sh dry --ideal "${ARGS[@]}" --out $Y/out/$i > $Y/out/$i.log 2>&1; echo "EXIT $? $(date +%H:%M:%S)" >> $Y/out/$i.log
else
  [ -e $R/ESTOP ] && { echo "ESTOP file: not starting"; exit 1; }
  ./run_bg.sh $i pick --execute --i-am-at-the-robot "${ARGS[@]}" --open-deg 18 --close-deg=${CLOSE:-$CL} --out $Y/out/$i
  while ! grep -q "^EXIT" $Y/out/$i.log 2>/dev/null; do sleep 1; done
fi
echo "GO DONE $(date +%H:%M:%S)"
