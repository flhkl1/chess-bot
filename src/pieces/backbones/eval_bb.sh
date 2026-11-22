#!/bin/bash
# usage: eval_bb.sh NAME ARCH CKPT   (e.g. eval_bb.sh dinov2_b bb:dinov2_b /path/squares.pt)
# Runs the repo's scorers (code from THIS worktree, so `bb:` archs resolve) with cwd = the data checkout (chess-bot-pieces), on: held-out videos, ChessQ (verified-30, automatic-50),
# Fenit, ChessReD2K test, Kripner overhead king. Outputs in <data checkout>/results/pieces/multiset/eval/NAME and results/pieces/overhead/probs_NAME.npz; copy to results/pieces/backbones/ afterwards.
W=/home/andrew/berkeley/cs180/final_project/chess-bot-backbones
cd /home/andrew/berkeley/cs180/final_project/chess-bot-pieces
PY=/home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python
N=$1; ARCH=$2; CK=$3
O=results/pieces/multiset/eval/$N; mkdir -p $O
$PY $W/src/pieces/multiset/eval_items.py --arch $ARCH --ckpt $CK --items data/pieces/multiset/items_test.json --out $O/video_test > $O/video_test.log 2>&1
$PY $W/src/pieces/real/stress/chessq_score.py --arch $ARCH --squares $CK --tag ${N}_v2b --auto_json chessq_auto.json --verified_json chessq_corners_final_v2.json > $O/chessq_before.log 2>&1
$PY $W/src/pieces/real/stress/chessq_score.py --arch $ARCH --squares $CK --tag ${N}_v2r2 --auto_json chessq_auto_r2.json --verified_json chessq_corners_final_v2.json > $O/chessq_after.log 2>&1
$PY $W/src/pieces/real/stress/fenit_score.py --arch $ARCH --ckpt $CK --tag all_$N --gt gt_all.json > $O/fenit.log 2>&1
$PY $W/src/pieces/real/stress/eval_crops.py --arch $ARCH --ckpt $CK --out $O/chessred_eval > $O/chessred.log 2>&1
$PY $W/src/pieces/real/real_report.py $O/chessred_report.json $N=$O/chessred_eval > $O/chessred_report.md 2>&1
$PY $W/src/pieces/overhead/score.py --arch $ARCH --ckpt $CK --tag $N > $O/overhead.log 2>&1
$PY $W/src/pieces/overhead/eval_king.py $N > $O/king.log 2>&1
echo "eval $N done $(date)" >> results/pieces/multiset/eval/done_bb.txt
