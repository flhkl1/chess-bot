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
