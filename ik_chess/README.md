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

## Results & presentation
(kept up to date as results land; status of every item is in `docs/REPORT.md`)
- Deck (feh): `results/ik_chess/feh/` (slides `NN-MM_name.png`, one caption each in `captions/<name>.txt`).
  View: `results/ik_chess/feh/show.sh` (= `feh -F -D 8 --info 'cat captions/$(basename %f .png).txt' *.png` from that folder).
  Regenerate from the eval jsonl / demo files: `python ik_chess/scripts/make_deck.py` (repo root).
- Demo videos (`ik_chess/demos/`, H.264): `pick_place_e7e5.mp4` (first, stock arm). The per-move-type clips and the two-robot
  Opera Game are listed in REPORT.md as they are produced.
- Interactive 3D viewer (`ik_chess/viewer/`, three.js 0.160.0, static folder, same look as the reference SO-101 simulator): smooth
  60 fps replay of a recorded game with orbit / overhead / wrist / top-down cameras, planned path + actual tool trace, joint and
  torque plots, move list and accuracy panel. Export a trace: `python ik_chess/viewer/export_bundle.py TRACE.npz --out ik_chess/viewer/data
  --name NAME --pgn games/x.pgn --title ... --players A,B [--log x_log.json]` (reads layout/arm from the trace meta, rebuilds the MuJoCo
  model for the meshes); view: `cd ik_chess/viewer && python -m http.server` then open `index.html`. Screenshots: `ik_chess/viewer/shots/`. Tracking: issue #64.
- Write-ups: `docs/REPORT.md` (status + measurements), `docs/REAL_ROBOT.md` (real-arm procedure), RESULTS.md entry "IK-only chess
  player" (repo root).
- Tracking: issue #28, draft PR #33 (branch `ik-chess`).
- Related subprojects: arm choice #31 / #44 (extended SO-101, `src/robot/arms/`), board geometry #35 / PR #37
  (`board_model.json`, `src/robot/board_geometry.py`), wrist probe #21, wrist camera module #30, real-arm runner #38.
