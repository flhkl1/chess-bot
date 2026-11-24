#!/bin/bash
# usage (cwd /content/repo): colab_eval.sh NAME RUNDIR   e.g. colab_eval.sh dinov2_b run_dinov2_b ; the checkpoint is read from Drive out/RUNDIR/squares.pt.
# Same scorers as eval_bb.sh, on the eval sets extracted from Drive chess_data/eval/eval_sets.tar; results/ (new files) are copied to $OUT.
N=$1; RD=$2; A=bb:$N
D=/content/drive/MyDrive/chess_data/backbones
CK=/content/ck_$N.pt; cp $D/out/$RD/squares.pt $CK || exit 1
O=results/pieces/multiset/eval/$N; mkdir -p $O results/pieces/overhead
P="python -u"; S=src/pieces
$P $S/multiset/eval_items.py --arch $A --ckpt $CK --items data/pieces/multiset/items_test.json --out $O/video_test > $O/video_test.log 2>&1; echo "video_test rc=$?"
$P $S/real/stress/chessq_score.py --arch $A --squares $CK --tag ${N}_v2b --auto_json chessq_auto.json --verified_json chessq_corners_final_v2.json > $O/chessq_before.log 2>&1; echo "chessq_before rc=$?"
$P $S/real/stress/chessq_score.py --arch $A --squares $CK --tag ${N}_v2r2 --auto_json chessq_auto_r2.json --verified_json chessq_corners_final_v2.json > $O/chessq_after.log 2>&1; echo "chessq_after rc=$?"
$P $S/real/stress/fenit_score.py --arch $A --ckpt $CK --tag all_$N --gt gt_all.json > $O/fenit.log 2>&1; echo "fenit rc=$?"
$P $S/real/stress/eval_crops.py --arch $A --ckpt $CK --out $O/chessred_eval > $O/chessred.log 2>&1; echo "chessred rc=$?"
$P $S/real/real_report.py $O/chessred_report.json $N=$O/chessred_eval > $O/chessred_report.md 2>&1
$P $S/overhead/score.py --arch $A --ckpt $CK --tag $N > $O/overhead.log 2>&1; echo "overhead rc=$?"
$P $S/overhead/eval_king.py $N > $O/king.log 2>&1
mkdir -p $OUT/results && cp -r $O $OUT/results/eval_$N
cp results/pieces/real/stress/*_${N}_* results/pieces/real/stress/fenit/*${N}* results/pieces/overhead/*${N}* $OUT/results/ 2>/dev/null
rm -f $CK; echo "eval $N finished"
