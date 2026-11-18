#!/bin/bash
# T2/T3 run: train one per-square arch on ChessReD2K train (ImageNet / DINOv2 init, nothing else), evaluate on ChessReD test (GT corners) and ChessQ (verified corners).
# usage: run_t2.sh NAME ARCH EPOCHS BS [lao_elev|lao_az|full]     (repo root; submitted through dibs by the caller)
PY=/home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python
N=$1; ARCH=$2; EP=$3; BS=$4; C=${5:-full}
case $C in lao_elev) F="--elev_lt 45";; lao_az) F="--white_half";; *) F="";; esac
O=results/pieces/real/stress/t2/${N}_$C
mkdir -p $O
$PY src/pieces/real/train_real.py --net squares --arch $ARCH --bs_sq $BS --epochs $EP --workers 6 --out $O/squares $F > $O/train.log 2>&1
$PY src/pieces/real/stress/eval_crops.py --arch $ARCH --ckpt $O/squares/squares.pt --out $O/eval >> $O/train.log 2>&1
$PY src/pieces/real/real_report.py $O/report.json ${N}_$C=$O/eval > $O/report.md 2>&1
if [ "$C" = "full" ] && [[ "$ARCH" != *upright* ]]; then $PY src/pieces/real/stress/chessq_score.py --arch $ARCH --squares $O/squares/squares.pt --tag ${N}_$C > $O/chessq.log 2>&1; fi
echo "t2 ${N}_$C done $(date)" >> results/pieces/real/stress/t2_runs.done
