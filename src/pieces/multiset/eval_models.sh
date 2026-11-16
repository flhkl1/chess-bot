#!/bin/bash
# usage: eval_models.sh NAME ARCH CKPT [chessreD]   Phase D evaluation of one per-square model on: accepted held-out video frames (items_test.json), ChessQ (verified-30 corners; fully automatic corners with the BASE and the
# round-2 BoardNet), Fenit (299 photos, GT corners). With 4th arg also ChessReD2K test (GT corners, per elevation bin).
cd /home/andrew/berkeley/cs180/final_project/chess-bot-pieces
PY=/home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python
N=$1; ARCH=$2; CK=$3
O=results/pieces/multiset/eval/$N; mkdir -p $O
$PY src/pieces/multiset/eval_items.py --arch $ARCH --ckpt $CK --items data/pieces/multiset/items_test.json --out $O/video_test > $O/video_test.log 2>&1
$PY src/pieces/real/stress/chessq_score.py --arch $ARCH --squares $CK --tag ${N}_v2b --auto_json chessq_auto.json --verified_json chessq_corners_final_v2.json > $O/chessq_before.log 2>&1
$PY src/pieces/real/stress/chessq_score.py --arch $ARCH --squares $CK --tag ${N}_v2r2 --auto_json chessq_auto_r2.json --verified_json chessq_corners_final_v2.json > $O/chessq_after.log 2>&1
$PY src/pieces/real/stress/fenit_score.py --arch $ARCH --ckpt $CK --tag all_$N --gt gt_all.json > $O/fenit.log 2>&1
if [ -n "$4" ]; then
  $PY src/pieces/real/stress/eval_crops.py --arch $ARCH --ckpt $CK --out $O/chessred_eval > $O/chessred.log 2>&1
  $PY src/pieces/real/real_report.py $O/chessred_report.json $N=$O/chessred_eval > $O/chessred_report.md 2>&1
fi
echo "eval $N done $(date)" >> results/pieces/multiset/eval/done.txt
