# π0.5 (replication of Kripner's sim king moves)

We do not write π0.5 code: everything runs Kripner's scripts in `third_party/vla-chess` (commit `0990d84d4a39`).

| Step | Where | Command |
|---|---|---|
| 1. Sim demos (scripted expert, both cameras, stage marks) | Mac, ~11 s/demo (`collect_mac.py` works around a macOS video-encoder crash; on Linux use `-m chess.sim.collect`) | `cd third_party/vla-chess && HF_LEROBOT_HOME=../../data/lerobot MUJOCO_GL=cgl PYTHONPATH=. ../../.venv-sim/bin/python ../../src/policy/collect_mac.py king_reach --n 400 --seed 7000 --style reach --workers 8` |
| 2. Hand the demos to Colab | Mac | `bash src/policy/zip_dataset.sh`, then upload `data/king_reach.zip` and `data/chess-bot.zip` to `My Drive/chess_pi05/` (or `upload_dataset.sh <hf_username>` for a HF dataset) |
| 3. Fine-tune `lerobot/pi05_base` | Colab A100 | `train_pi05.ipynb` (paper recipe: bf16, effective batch 32, top 18 VLM layers, stage prediction) |
| 4. Evaluate in sim (Q0) | Colab | last cells of the notebook: `chess.sim.eval_e2e` on `schedules/easy_v1.json` and `hard_v1.json` |
| 5. Moved board (Q1-Q3) | Colab | `eval_moved.py` (to do) |

Seed 7000 is the first part of the paper's training chain, so our 400 demos are the paper's first 400.
The paper trains with 8 GPUs; one A100 for one night trains a smaller budget, so compare against the paper's curve at a similar demo count and step count, not its best number.

## Extended SO-101 (issue #39)
The arm is moving to the Extended SO-101 (upper arm 165 mm, forearm 185 mm, `src/robot/arms/`), so the stock-arm policy `pi05_king_reach_v1` is retrained. Kripner's code is untouched; `extended/apply_extended_arm.py <vla-chess dir> [--arm short|long] [--upper-ext dU --fore-ext dF] [--cell-mm S --board-x X --board-y Y]` turns a checkout into the chosen arm's twin (default `short` = stock; `extended` = +50/+50 mm (PR #34), `long` = +125/+125 mm (chosen 57 mm arm, #44): link offsets, masses, meshes, a re-solved READY stance; `--cell-mm` scales pieces and board; `--lift-limit-deg LO HI` clips shoulder_lift, default -58 100 for the lengthened arms, and re-solves READY inside it). Run every vla-chess command below from that patched copy.

| Step | Where | Command |
|---|---|---|
| 1. Sim demos on the extended arm | any Linux box, CPU (dibs: 3-4 cores, 5 GB) | `cp -r third_party/vla-chess /tmp/vla-ext && python src/policy/extended/apply_extended_arm.py /tmp/vla-ext --arm extended && cd /tmp/vla-ext && HF_LEROBOT_HOME=<dir> MUJOCO_GL=egl PYTHONPATH=. python <repo>/src/policy/collect_mac.py king_reach_ext --n 400 --seed 7000 --style reach --workers 3` |
| 2. Hand to Colab | | `(cd <dir>/local/king_reach_ext && zip -q -r -0 king_reach_ext.zip .)`, `git archive -o chess-bot-ext.zip HEAD src/policy src/robot/arms src/sim src/board`; both to `My Drive/chess_pi05/` |
| 3. Fine-tune from v1 + eval | Colab A100 | `train_pi05_extended.ipynb` (clones Kripner twice: stock for the baseline, patched for the new arm) |

Notes. Use `collect_mac.py` on Linux too when RAM is limited: the stock collector's unbounded video queue grew past 5 GB. A real extended follower needs its own calibration JSON (`arm/so101_follower_calib.json`); the sim keeps the stock tick<->degree map, which is only a relabelling of the joint angle.

### Later: real teleop demos on the long follower (user decision: the LEADER stays stock)
Part 2/3 of `train_pi05.ipynb` apply unchanged once the arm is built: start from the long-arm sim checkpoint (`pi05_king_reach_long57_v1`, from the dataset `king_reach_long57`) instead of `pi05_king_reach_v1`. Record with `record_demos.py`. The leader is a STOCK SO-101 and teleoperation maps joint angles 1:1, so the recorded `action` and `observation.state` are in the follower's joint angles, the same quantities the sim demos use (the 6-dim action space is identical; only the same angles put the fingertip at different places on the long arm). Consequences for the plan:
- A stock leader moved by hand sweeps the long follower's fingertip over a larger arc for the same hand motion, so teleoperate slowly and watch the follower, not the leader.
- Clip the commanded shoulder_lift to the follower's soft limit, -58 deg to +100 deg (spring post behind the shoulder; hard stop -60 deg): in the recording loop and in any policy rollout. The sim generator applies the same clip (`--lift-limit-deg`).
- Recalibrate the follower (its own calibration JSON) and use your own camera intrinsics as in Part 3; the sim keeps the stock tick-to-degree map, which only relabels the joint angle.
- The grasp heights, hover heights and pieces of the sim are scaled to the 57 mm board; use the real board's dimensions when judging real demos.

### Results & presentation (extended-arm retrain)
- Deck (feh, captions per slide): `results/pi05_extended/feh/` (overview, demo frames, training curves, eval). View: `feh --scale-down --auto-zoom --draw-tinted -S filename -D 6 results/pi05_extended/feh/*.png` with each slide's caption in `results/pi05_extended/feh/captions/` (add `--info "cat results/pi05_extended/feh/captions/%n.txt"` for the overlay). Regenerate: `python src/policy/extended/make_deck.py`.
- Rollout and demo videos: `results/pi05_extended/videos/`.
- Numbers: `RESULTS.md`, entry "π0.5 retrained for the EXTENDED SO-101 (issue #39)". Discussion and progress: issue #39, draft PR #40.
- Related: arm choice (issue #31, PR #44; `src/robot/arms/README.md`), IK player (issue #28).
- Status: the 30.9 mm board / 165-185 mm arm run is a pipeline test; the full run follows the final all-green configuration.

### Colab GPUs: detection and presets
Colab Pro gives whatever GPU is free (an A100, else an L4, sometimes a T4), whatever the runtime type asked for. Both notebooks (`train_pi05.ipynb`, `train_pi05_extended.ipynb`) detect it in a cell before training (`nvidia-smi` and `torch.cuda.get_device_name()`), print it, pick a preset from `src/policy/gpu_presets.py` and record GPU + preset + estimate in `run_meta.json` next to the checkpoints on Drive (`chess_pi05/<run>/run_meta.json`). The EFFECTIVE batch is always 32 (the paper's); only the split between per-step batch and accumulation changes. The plan cell prints estimated hours and compute units for the requested steps and stops if they exceed `BUDGET_UNITS`. Checkpoints go to Drive every `save_every` steps (about 40-50 minutes of training on any GPU), so a recycled runtime loses at most that; re-run all cells and training resumes.

| GPU | preset | batch x accum | dtype | VLM layers trained | step time (estimate) | steps/h | units/h |
|---|---|---|---|---|---|---|---|
| A100 80 GB (also H100, G4) | `A100-80G` | 8 x 4 | bf16 | 10 | 5.0 s | 720 | 11.77 |
| A100 40 GB | `A100-40G` | 8 x 4 | bf16 | 10 | 5.6 s | 640 | 11.77 |
| L4 24 GB | `L4-24G` | 2 x 16 | bf16 | 6 | ~19 s | ~190 | 4.82 |
| T4 16 GB | refused | - | fp16 | - | - | - | 1.84 |

A100 numbers come from the 6,400-step `pi05_king_reach_v1` run; the L4 time is an estimate (FLOPs ratio) until a run measures it, and units per step are then about the same on both (A100 ~0.0033, L4 ~0.0071 units per step at these numbers: the A100 is cheaper per step, the L4 only per hour). All presets use gradient checkpointing. A T4 has no bf16 and 16 GB, which pi0.5 does not fit with an optimizer: the notebook stops with a message to change the runtime (`select(..., force=True)` overrides). Tests: `pytest tests/test_gpu_presets.py` (selection logic with mocked GPU names, the batch invariant, budget stop, and both notebooks' detection cells executed with mocked GPUs).

### Colab rendering: install the NVIDIA EGL driver
Colab's image has only Mesa's EGL, so MuJoCo `MUJOCO_GL=egl` silently renders on the CPU (llvmpipe): both cameras of one 664-frame demo took 138.6 s (GPU idle). `apt-get install libnvidia-gl-<driver major>` (e.g. 580) adds the NVIDIA EGL ICD and the same render takes 1.7 s (80x), leaving AV1 encoding (~16 s per demo) and planning+physics (1.4 s) as the cost. The setup cells of `train_pi05.ipynb`, `train_pi05_extended.ipynb` and `gen_long57_colab.ipynb` do it; the closed-loop evals need it too. `src/policy/extended/prof_gen.py` prints the breakdown.
Future option (not used, to keep the dataset format identical to the stock LeRobot pipeline): with the GPU renderer, demo generation is bound by CPU AV1 encoding (SVT-AV1, ~16 s per 664-frame demo; 4 borders in parallel on 12 vCPUs: ~1.1 min per demo per border). An NVENC AV1 encoder could cut that, but GOP structure and pixel format would have to be matched to what LeRobot writes before mixing the data with the stock datasets.

### Colab cost guard and the long-arm run
`src/policy/colab_guard.py` (tests: `tests/test_colab_guard.py`): every notebook that spends units starts it. A heartbeat line every 2 minutes with elapsed hours and estimated units; an idle watchdog that releases the runtime when no job process (`finetune_real`, `eval_e2e`, `collect_mac`) has run for 8 minutes; `finish()` prints the units used and calls `google.colab.runtime.unassign()`. `train_pi05_long57.ipynb` is the long-arm run: it refuses to start unless `king_reach_long57_summary.json` shows a complete merged dataset, checks the action/state dimension is 6, uses a shuffled split so validation covers all four borders, trains from `pi05_king_reach_v1` (A100: 2000 steps, L4: 800, T4 refused; hard cap 50 units, evals included), aborts itself at step 300 if the loss is NaN or not falling, saves to Drive every 500 steps (300 on an L4) and resumes from the newest one, then runs three 30-trial evals (new policy on the long sim, v1 on the stock sim, v1 zero-shot on the long sim) and releases the runtime.
Auto-sizing and GPU use (`train_pi05_long57.ipynb`): before the real run a probe cell tries micro-batch 32, 16 (no gradient checkpointing), then 16, 8, 4 with checkpointing, 40 optimizer steps each, and takes the first that fits 85% of GPU memory; the effective batch stays 32 by accumulation. It sets the loader workers to the vCPU count (the AV1 decode is CPU work), measures the real s/step and GPU utilisation, warns if the GPU is under 70% busy, and re-plans the units from the measured step time. Every heartbeat line (every 2 minutes, in the cell) shows GPU utilisation and memory; the training cell prints the GPU utilisation at step 50. Options if the loader still starves the GPU: NVDEC (torchcodec CUDA) decode or a pre-decoded uint8 cache on the runtime's local disk.

## SmolVLA hybrid (sim, wrist camera only)
IK hover and carry, SmolVLA grasp and set-down, on the +50/+50 mm arm: code in [`smolvla_hybrid/`](smolvla_hybrid/README.md), results in [`results/vla_hybrid_smolvla/`](../../results/vla_hybrid_smolvla/README.md).
