R=/content/drive/MyDrive/vla-chess-results
O=$R/handoff_fix
mkdir -p $O /content/fixev
st(){ echo "$(date +%H:%M) $1" >> /content/fix_stage; cp /content/fix_stage $O/stage.txt; }
st setup
mkdir -p $R/smolvla_hybrid && cp -R /content/smolvla_hybrid/. $R/smolvla_hybrid/
bash /content/smolvla_hybrid/setup_vla_chess.sh /content/vla-chess > /content/setup.log 2>&1 || { st SETUP_FAIL; cp /content/setup.log $O/; exit 1; }
cd /content/vla-chess
pip install -q "lerobot[smolvla,dataset]==0.6.1" mujoco==3.12.0 trimesh rtree opencv-python-headless imageio accelerate > /content/pip.log 2>&1 || { st PIP_FAIL; cp /content/pip.log $O/; exit 1; }
python -c "import torch, lerobot, mujoco; assert torch.cuda.is_available()" > /content/import.log 2>&1 || { st IMPORT_OR_CUDA_FAIL; cp /content/import.log $O/; exit 1; }
E=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
[ -f $E ] || { mkdir -p $(dirname $E); printf '{"file_format_version":"1.0.0","ICD":{"library_path":"libEGL_nvidia.so.0"}}\n' > $E; }
export SO101_ARM=ext HF_LEROBOT_HOME=/content/vla-data MUJOCO_GL=egl PYOPENGL_PLATFORM=egl PYTHONUNBUFFERED=1
mkdir -p /content/vla-data/local
[ -d /content/vla-data/local/skills_ext_s0 ] || tar xf $R/skills_ext_shards.tar -C /content/vla-data/local skills_ext_s0 || { st DATA_FAIL; exit 1; }
[ -d /content/ckpt2 ] || cp -r $R/skills_ext2_final/ckpt/pretrained_model /content/ckpt2 || { st CKPT_FAIL; exit 1; }
for n in 5 15; do cp $R/skills_ext2_final/evals3/ns0_n$n/trials.json /content/fixev/run2_n$n.json; done
st "ready nproc=$(nproc)"
A="--ckpt /content/ckpt2 --data skills_ext_s0 --schedule schedules/hard_v1.json --noise-scale 0"
python -m chess.sim.eval_hybrid $A --k 2 --noise-mm 5 --out /content/fixev/smoke_hc > /content/fixev/smoke_hc.log 2>&1 || { st SMOKE_HC_FAIL; cp /content/fixev/smoke_hc.log $O/; exit 1; }
python -m chess.sim.eval_hybrid $A --k 2 --noise-mm 5 --scripted-close --out /content/fixev/smoke_sc > /content/fixev/smoke_sc.log 2>&1 || { st SMOKE_SC_FAIL; cp /content/fixev/smoke_sc.log $O/; exit 1; }
st "smoke ok $(grep -h 'success (lenient)' /content/fixev/smoke_*.log | tr -s ' ' | tr '\n' ';')"
export OMP_NUM_THREADS=1
run(){ t=$1; shift; [ -f /content/fixev/$t/summary.json ] && return; python -m chess.sim.eval_hybrid $A --k 100 "$@" --out /content/fixev/$t > /content/fixev/$t.log 2>&1 & P="$P $!:$t"; }
waitall(){ for j in $P; do wait ${j%%:*} && st "ok ${j#*:}" || { st "EVAL_FAIL ${j#*:}"; kill $SYNC; cp -r /content/fixev/. $O/; exit 1; }; done; P=""; }
( while true; do cp -r /content/fixev/. $O/ 2>/dev/null; sleep 300; done ) &
SYNC=$!
P=""
st "wave 1/3: hc_n5 sc_n5"
run hc_n5 --noise-mm 5 --handoff command
run sc_n5 --noise-mm 5 --handoff command --scripted-close
waitall
python /content/fix/compare.py /content/fixev > /content/fixev/compare_wave1.txt 2>&1
cp -r /content/fixev/. $O/
st "wave 2/3: hc_n15 sc_n15"
run hc_n15 --noise-mm 15 --handoff command
run sc_n15 --noise-mm 15 --handoff command --scripted-close
waitall
st "wave 3/3: base_n5"
run base_n5 --noise-mm 5 --handoff measured
waitall
kill $SYNC
python /content/fix/compare.py /content/fixev > /content/fixev/compare.txt 2>&1
cp -r /content/fixev/. $O/
st ALL_DONE
