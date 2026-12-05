# SmolVLA hybrid king move (simulation)

**What it is:** IK brings the arm above the king. SmolVLA grasps it and sets it down using only the wrist camera. IK lifts, carries and returns home.

**Results and failure analysis:** [`results/vla_hybrid_smolvla/README.md`](../../../results/vla_hybrid_smolvla/README.md).

**Sources:**
- The code builds on [Kripner/vla-chess](https://github.com/Kripner/vla-chess) at commit `0990d84` (Apache-2.0).
- The extended arm (upper arm and forearm +50 mm each) comes from [rabhishek100/so101-6dof-and-extended-versions](https://github.com/rabhishek100/so101-6dof-and-extended-versions) (Apache-2.0).
- It is built from that repo's link meshes by `build_ext.py`, so it is a different model from the +50/+50 twin made by [`../extended/apply_extended_arm.py`](../extended/apply_extended_arm.py). The two have not been compared.

## Layout

| Path | What it is |
|---|---|
| `setup_vla_chess.sh` | Clones Kripner/vla-chess at `0990d84` into a folder and turns it into our checkout (patch, overlay, arm meshes). Safe to re-run. |
| `vla-chess.patch` | Small edits to upstream files. `SO101_ARM=ext` selects the extended arm (`arm/so101_kin.py`, `chess/sim/scene.py`). Training uses the fork start method on Linux (`chess/train/finetune_real.py`). |
| `overlay/chess/sim/hybrid.py` | The A–E driver: IK hover with aim error, IK carry and home, the scripted (expert) pick and place, and the grip gauges. |
| `overlay/chess/sim/collect_skills.py` | Records the expert's grasp (B) and set-down (D) as LeRobot episodes from the wrist camera. |
| `overlay/chess/sim/eval_hybrid.py` | Evaluates the IK oracle, blind IK or a SmolVLA checkpoint on a schedule. Writes `summary.json` and `trials.json`. |
| `overlay/assets/so101_ext/` | The extended arm: `build_ext.py`, the generated `so101.xml` and `so101.urdf`, and the two lengthened link meshes. The stock meshes are copied in by the setup script. |
| `colab/vla_chess_hybrid.ipynb` | Step by step: data on a CPU runtime, then training and evaluation on an L4. |
| `colab/run1_train_eval.sh` | Run 1 unattended: setup, IK baselines, 8k training steps, evaluations. Resumes from Drive. |
| `colab/run2_train.sh`, `colab/run2_eval_noise.sh` | Run 2: 16k more steps, then evaluations at sampling noise 1, 0.5 and 0. |
| `colab/handoff_eval/` | The 2026-12-05 evaluation of the hand-off fix and the expert close on a T4. `fix_eval.sh` runs five 100-move evaluations, two at a time, `compare.py` tabulates the failures, and `watch_fix.py` shuts the runtime down afterwards. |
| `scripts/vla_video.py` | Expert vs VLA side-by-side video of one success and one failure. |
| `scripts/cam_probe.py` | Wrist-camera probe: can one hover image locate the king? |

## Quick start

```bash
bash src/policy/smolvla_hybrid/setup_vla_chess.sh /tmp/vla-hybrid
cd /tmp/vla-hybrid
pip install "lerobot[smolvla,dataset]==0.6.1" mujoco==3.12.0 trimesh rtree opencv-python-headless imageio accelerate
SO101_ARM=ext MUJOCO_GL=egl python -m chess.sim.eval_hybrid --ik --schedule schedules/hard_v1.json --k 2 --noise-mm 5 --out /tmp/ik_smoke
```

- This 2-move smoke test takes about 1 s and should report 2/2. On a Mac, use `MUJOCO_GL=cgl`.
- Every command needs `SO101_ARM=ext`. Without it you get the stock arm.

## The pipeline

Set `HF_LEROBOT_HOME` to a data folder and run everything from the checkout.

1. **Data (CPU):** 4 shards × 125 moves = 1,000 episodes.
   ```bash
   for s in 0 1 2 3; do python -m chess.sim.collect_skills skills_ext_s$s --n 125 --seed $((7000+s)) --noise-mm 15 --workers 2 & done; wait
   ```
   - It took about 1.75 h per shard on the Colab CPU runtime.
   - Team rule: CPU-heavy work goes through `dibs`.
2. **Run 1 (GPU):**
   ```bash
   python -m chess.train.finetune_real skills_ext_s0 skills_ext_s1 skills_ext_s2 skills_ext_s3 --pretrained lerobot/smolvla_base --no-use-overhead --control-hz 15 --batch 32 --steps 8000 --lr 1e-4 --warmup 500 --rollout-every 0 --final-rollout-k 0 --no-wandb --val-first 6 --save-every 2000 --out out/skills_ext
   ```
3. **Run 2:** the same command with `--pretrained <run-1 checkpoint>/pretrained_model --steps 16000` (see `colab/run2_train.sh`).
4. **Evaluate** (the first line is the best setting so far):
   ```bash
   python -m chess.sim.eval_hybrid --ckpt out/skills_ext2 --data skills_ext_s0 --schedule schedules/hard_v1.json --k 100 --noise-mm 5 --noise-scale 0 --scripted-close --out evals/smolvla_n5
   python -m chess.sim.eval_hybrid --ik [--blind] --schedule schedules/hard_v1.json --k 100 --noise-mm 5 --out evals/ik_n5
   ```

## `eval_hybrid.py` options worth knowing

- `--noise-mm`: radius of the aim error at the IK hover (5 and 15 mm in our tables).
- `--noise-scale`: SmolVLA's sampling noise. Use **0** (deterministic); the default 1 jitters and topples the king.
- `--ik`: the scripted oracle, aimed at the true king position. `--ik --blind`: grasps at the aimed hover without correction.
- `--handoff command|measured`: where IK starts when it takes over from the VLA.
  - `command`, the default, continues from the last *commanded* pose. `measured` restarts from the measured pose, as in runs 1 and 2.
  - **It makes no difference** (33% vs 35% at 5 mm on a T4). The policy's own grip command already has no squeeze.
- `--scripted-close`: the VLA positions the jaw, then the expert closes until the jaw stops on the king and adds a fixed preload.
  - **The best setting so far:** 46% at 5 mm and 31% at 15 mm (run 2, `--noise-scale 0`, T4).

## On Colab

1. Copy this folder to `MyDrive/vla-chess-results/smolvla_hybrid`.
2. Mount Drive and run the notebook, or `bash .../colab/run1_train_eval.sh`.
3. For `colab/handoff_eval/`, copy this folder to `/content/smolvla_hybrid` and `handoff_eval/` to `/content/fix`. Then run `nohup bash /content/fix/fix_eval.sh > /content/fix.out 2>&1 &` in the terminal and `exec(open('/content/fix/watch_fix.py').read())` in a notebook cell.
   - It needs the run-2 checkpoint and the demonstration shards on Drive.
   - It takes about 1 h 45 min on a T4.
   - Run at most two evaluations at a time on a T4. Each one takes about 2.2 GB of RAM, and five at once crashed the runtime.

Results, logs and checkpoints are written to `MyDrive/vla-chess-results`.

## Not in git

These are on the Colab account's Google Drive (`vla-chess-results/`); ask for access:
- the 1.1 GB of demonstrations (`skills_ext_shards.tar`);
- the run 1 and run 2 checkpoints;
- the per-trial logs;
- the expert-vs-VLA videos.
