#!/bin/bash
R=~/Desktop/chess/chess-bot-long-arm; Y=~/Desktop/chess/yuan-closed-loop; cd $Y
export CL_CFG=$Y/ik_real_long.wristonly.json
ARGS=(--decisive --a1 dark --fen "8/8/8/4p3/8/8/8/8 w - - 0 1" --square e5 --to e4 --piece-mm 42 --grasp-mm 16 --radius-mm 6 --pad-radius-mm 7 --close-margin-mm 9 --max-step-mm 40 --max-total-mm 45 --no-nadir-look --read-gate-mm 6 --look-retries 2 --few-corners 3 --place-upright 2 --tcp-bias-mm=0,5,-8)
for i in "$@"; do
  [ -e $R/ESTOP ] && { echo "ESTOP file: stopping"; break; }
  [ -e $Y/STOP_MULTI ] && { echo "STOP_MULTI: stopping"; break; }
  rm -rf $Y/out/$i $Y/out/$i.log
  ./run_bg.sh $i pick --execute --i-am-at-the-robot "${ARGS[@]}" --open-deg 18 --close-deg=-7 --out $Y/out/$i
  while ! grep -q "^EXIT" $Y/out/$i.log 2>/dev/null; do sleep 1; done
  sleep 8
done
echo "MULTI DONE $(date +%H:%M:%S)"
