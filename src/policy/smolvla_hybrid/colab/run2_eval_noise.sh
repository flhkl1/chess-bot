# run 2 evals at sampling noise 0 and 0.5, 5 and 15 mm aim error, 100 moves each; starts once run2_train.sh has trained
R=/content/drive/MyDrive/vla-chess-results
L=$R/live2/evals3
mkdir -p $L /content/evals3
while ! grep -q trained /content/stage2; do
  grep -q TRAIN_FAIL /content/stage2 && { echo TRAIN_FAIL > /content/eval3_status; exit 1; }
  sleep 60
done
cd /content/vla-chess
export SO101_ARM=ext HF_LEROBOT_HOME=/content/vla-data MUJOCO_GL=egl PYOPENGL_PLATFORM=egl PYTHONUNBUFFERED=1
P=""
for ns in 0 0.5; do
  for n in 5 15; do
    t=ns${ns}_n$n
    [ -f $L/$t/summary.json ] && continue
    python -m chess.sim.eval_hybrid --ckpt /content/out/skills_ext2 --data skills_ext_s0 --schedule schedules/hard_v1.json --k 100 --noise-mm $n --noise-scale $ns --out /content/evals3/$t > /content/evals3/$t.log 2>&1 &
    P="$P $!:$t"
  done
done
( while true; do cp -r /content/evals3/. $L/ 2>/dev/null; sleep 120; done ) &
S=$!
for j in $P; do
  wait ${j%%:*} && echo "ok ${j#*:}" >> /content/eval3_status || echo "FAIL ${j#*:}" >> /content/eval3_status
done
kill $S
cp -r /content/evals3/. $L/
mkdir -p $R/skills_ext2_final/evals3 && cp -r /content/evals3/. $R/skills_ext2_final/evals3/
echo DONE >> /content/eval3_status
