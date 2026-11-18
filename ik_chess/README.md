# ik_chess: an IK-only chess player for the SO-101 (issue #28)

No learned policy. Pieces are located from cameras, moved with inverse kinematics, and every path is checked against
the MuJoCo model before it runs, so that no other piece is knocked over.

Status: WORK IN PROGRESS, see `docs/REPORT.md` for what works and what does not yet.

## Layout
- `ik_chess/geometry.py`: `Layout` (board, trays, clock; everything parametrised), `layout_for(square, arm)`.
- `ik_chess/scene.py`: MuJoCo scene (SO-101 variants, board, 32 pieces + 2 spare queens, trays, clock, cameras).
- `ik_chess/pieces.py`: Staunton lathe meshes from measured radius profiles (convex-slice collision).
- `ik_chess/arm.py`: IK (damped least squares on the MJCF) and the servo executor.
- `ik_chess/motion.py`: collision-checked pick / place / press-clock primitives.
- `ik_chess/player.py`: python-chess moves (normal, capture, castling, en passant, promotion, clock) and scoring.
- `ik_chess/world.py`: scene + piece registry + ground truth (scoring only; the oracle mode is flagged).
- `ik_chess/record.py`: mp4 recorder. `scripts/`: demo, evaluation, probes. `demos/`: small mp4s.
- Wrist camera: shared module `src/robot/wrist_cam.py` (repo root).

## Run
```
export MUJOCO_GL=osmesa            # EGL does not work on this machine
PY=/home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python
$PY ik_chess/scripts/demo_pick_place.py out.mp4          # e7-e5 with random offsets, records a video
$PY ik_chess/scripts/t_moves.py "<fen>" e7e5 oracle      # one move of any type
$PY ik_chess/scripts/eval_sim.py --out r.jsonl --games 3 --trials 6   # metrics over random positions
```
Licences: `ik_chess/assets/so101/LICENSE-vla-chess-Apache-2.0` (arm model and contact tuning from Kripner's vla-chess,
Apache-2.0). Stockfish (GPL-3.0) is not used yet; it would be downloaded into the gitignored `tools/`.
