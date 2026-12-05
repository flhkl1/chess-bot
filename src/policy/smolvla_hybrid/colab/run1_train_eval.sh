# run 1 on a Colab GPU runtime (L4): setup, IK baselines, SmolVLA 8k steps, evals; resumes from Drive; needs Drive mounted
# usage: nohup bash run1_train_eval.sh > /content/gpu.out 2>&1 &
R=/content/drive/MyDrive/vla-chess-results
L=$R/live
mkdir -p $L/evals
st(){ echo "$(date +%H:%M) $1" >> /content/gpu_stage; cp /content/gpu_stage $L/gpu_stage.txt; }
st setup
cd /content
bash $R/smolvla_hybrid/setup_vla_chess.sh /content/vla-chess
cd /content/vla-chess
pip install -q "lerobot[smolvla,dataset]==0.6.1" mujoco==3.12.0 trimesh rtree opencv-python-headless imageio accelerate > /content/pip.log 2>&1 || { st PIP_FAIL; cp /content/pip.log $L/; exit 1; }
python -c "import torch, lerobot, mujoco; assert torch.cuda.is_available()" > /content/import.log 2>&1 || { st IMPORT_OR_CUDA_FAIL; cp /content/import.log $L/; exit 1; }
command -v rsync > /dev/null || apt-get -qq install -y rsync > /dev/null
E=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
[ -f $E ] || { mkdir -p $(dirname $E); printf '{"file_format_version":"1.0.0","ICD":{"library_path":"libEGL_nvidia.so.0"}}\n' > $E; }
export SO101_ARM=ext HF_LEROBOT_HOME=/content/vla-data MUJOCO_GL=egl PYOPENGL_PLATFORM=egl PYTHONUNBUFFERED=1
mkdir -p /content/vla-data/local /content/evals /content/out
[ -d /content/vla-data/local/skills_ext_s3 ] || tar xf $R/skills_ext_shards.tar -C /content/vla-data/local
st data_restored
C=/content/out/skills_ext/checkpoints
if [ ! -d $C ] && ls -d $L/ckpt/[0-9]* > /dev/null 2>&1; then
  mkdir -p $C && cp -r $L/ckpt/. $C/
  ln -sfn $(basename $(ls -d $C/[0-9]* | sort | tail -1)) $C/last
  st resumed_from_$(readlink $C/last)
fi
( while true; do
    cp /content/*.log $L/ 2>/dev/null
    cp -r /content/evals/. $L/evals/ 2>/dev/null
    [ -d $C ] && rsync -a --delete --no-links $C/ $L/ckpt/ 2>/dev/null
    sleep 300
  done ) &
SYNC=$!
D="skills_ext_s0 skills_ext_s1 skills_ext_s2 skills_ext_s3"
H=schedules/hard_v1.json
P=""
for n in 5 15; do
  for m in oracle blind; do
    [ -f $L/evals/ik_${m}_n$n/summary.json ] && continue
    B=""; [ $m = blind ] && B=--blind
    nice -n 19 python -m chess.sim.eval_hybrid --ik $B --schedule $H --k 100 --noise-mm $n --out /content/evals/ik_${m}_n$n > /content/evals/ik_${m}_n$n.log 2>&1 &
    P="$P $!:ik_${m}_n$n"
  done
done
if [ ! -f $L/e2e_ok ]; then
  python -m chess.train.finetune_real $D --pretrained lerobot/smolvla_base --no-use-overhead --control-hz 15 --batch 8 --steps 30 --save-every 30 --val-every 1000 --rollout-every 0 --final-rollout-k 0 --no-wandb --num-workers 4 --val-first 6 --out /content/out/e2e_check > /content/e2e.log 2>&1 || { st E2E_TRAIN_FAIL; cp /content/e2e.log $L/; kill $SYNC; exit 1; }
  python -m chess.sim.eval_hybrid --ckpt /content/out/e2e_check --data skills_ext_s0 --schedule $H --k 2 --out /content/evals/e2e_check >> /content/e2e.log 2>&1 && { st e2e_ok; touch $L/e2e_ok; } || st E2E_EVAL_FAIL_continuing
fi
if [ ! -f $L/trained ]; then
  st training
  python -m chess.train.finetune_real $D --pretrained lerobot/smolvla_base --no-use-overhead --control-hz 15 --batch 32 --steps 8000 --lr 1e-4 --warmup 500 --rollout-every 0 --final-rollout-k 0 --no-wandb --num-workers 8 --val-first 6 --val-every 1000 --save-every 2000 --out /content/out/skills_ext > /content/train.log 2>&1 || { st TRAIN_FAIL; cp /content/train.log $L/; kill $SYNC; exit 1; }
  rsync -a --delete --no-links $C/ $L/ckpt/
  O=$R/skills_ext_final
  mkdir -p $O/ckpt
  cp -r $C/last/pretrained_model $O/ckpt/
  cp /content/out/skills_ext/provenance.json /content/train.log $O/ 2>/dev/null
  touch $L/trained
  st trained
fi
for n in 5 15; do
  [ -f $L/evals/smolvla_n$n/summary.json ] && continue
  python -m chess.sim.eval_hybrid --ckpt /content/out/skills_ext --data skills_ext_s0 --schedule $H --k 100 --noise-mm $n --out /content/evals/smolvla_n$n > /content/evals/smolvla_n$n.log 2>&1 &
  P="$P $!:smolvla_n$n"
done
st evaluating
for j in $P; do
  wait ${j%%:*} && st "ok ${j#*:}" || st "EVAL_FAIL ${j#*:}"
done
kill $SYNC
cp /content/*.log $L/ 2>/dev/null
cp -r /content/evals/. $L/evals/
cp -r /content/evals $R/skills_ext_final/ 2>/dev/null
st ALL_DONE
