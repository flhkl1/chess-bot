# run 2, same runtime after run 1: 16k more steps from the run-1 checkpoint, then evals at the default sampling noise
R=/content/drive/MyDrive/vla-chess-results
L=$R/live2
mkdir -p $L/evals
st(){ echo "$(date +%H:%M) $1" >> /content/stage2; cp /content/stage2 $L/stage.txt; }
st start
cd /content/vla-chess
export SO101_ARM=ext HF_LEROBOT_HOME=/content/vla-data MUJOCO_GL=egl PYOPENGL_PLATFORM=egl PYTHONUNBUFFERED=1
C=/content/out/skills_ext2/checkpoints
if [ ! -d $C ] && ls -d $L/ckpt/[0-9]* > /dev/null 2>&1; then
  mkdir -p $C && cp -r $L/ckpt/. $C/
  ln -sfn $(basename $(ls -d $C/[0-9]* | sort | tail -1)) $C/last
  st resumed_from_$(readlink $C/last)
fi
( while true; do
    cp /content/train2.log $L/ 2>/dev/null
    cp -r /content/evals2/. $L/evals/ 2>/dev/null
    [ -d $C ] && rsync -a --delete --no-links $C/ $L/ckpt/ 2>/dev/null
    sleep 300
  done ) &
SYNC=$!
D="skills_ext_s0 skills_ext_s1 skills_ext_s2 skills_ext_s3"
mkdir -p /content/evals2
if [ ! -f $L/trained ]; then
  st training
  python -m chess.train.finetune_real $D --pretrained $R/skills_ext_final/ckpt/pretrained_model --no-use-overhead --control-hz 15 --batch 32 --steps 16000 --lr 1e-4 --warmup 500 --rollout-every 0 --final-rollout-k 0 --no-wandb --num-workers 8 --val-first 6 --val-every 2000 --save-every 4000 --out /content/out/skills_ext2 > /content/train2.log 2>&1 || { st TRAIN_FAIL; cp /content/train2.log $L/; kill $SYNC; exit 1; }
  rsync -a --delete --no-links $C/ $L/ckpt/
  O=$R/skills_ext2_final
  mkdir -p $O/ckpt
  cp -r $C/last/pretrained_model $O/ckpt/
  cp /content/out/skills_ext2/provenance.json /content/train2.log $O/ 2>/dev/null
  touch $L/trained
  st trained
fi
P=""
for n in 5 15; do
  [ -f $L/evals/smolvla2_n$n/summary.json ] && continue
  python -m chess.sim.eval_hybrid --ckpt /content/out/skills_ext2 --data skills_ext_s0 --schedule schedules/hard_v1.json --k 100 --noise-mm $n --out /content/evals2/smolvla2_n$n > /content/evals2/smolvla2_n$n.log 2>&1 &
  P="$P $!:smolvla2_n$n"
done
st evaluating
for j in $P; do
  wait ${j%%:*} && st "ok ${j#*:}" || st "EVAL_FAIL ${j#*:}"
done
kill $SYNC
cp /content/train2.log $L/ 2>/dev/null
cp -r /content/evals2/. $L/evals/
mkdir -p $R/skills_ext2_final/evals && cp -r /content/evals2/. $R/skills_ext2_final/evals/
st ALL_DONE
