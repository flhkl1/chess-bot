# Camera placement study (issue #20)

Pipeline (all CPU; heavy steps go through `dibs`), run from the repo root with the chess-bot venv. Diagonal-camera study (final): `complement.py` -> `complement_analyze.py` -> `mount_check.py` -> `export_pose.py` -> `figs3.py` -> `deck2.py`; steps 1-6 below are the earlier occlusion study:

1. `positions.py results/pieces/camera/positions.json`  300 real positions (needs `data/pieces/pgn/games.pgn` from the chess-bot-pieces worktree).
2. `sweep.py --out DIR` elevation x azimuth sweep (add `--king 50|75`, `--dist-factors`); `BOARD_CELL=50 KING_MM=95` env for a 50 mm board.
3. `arm_sweep.py DIR OUT.json` arm metrics per placement (`ARM=stock|extended`; the extended URDF comes from branch `arm-choice`, set `ARM_EXT_URDF`).
4. `analyze.py DIR OUT.csv [arm.json]` table; `final_cams.py OUT.json [candidates.json]` exact candidate poses; `bsearch.py` option-B search.
5. `validate.py` (mask painter vs z-buffer), `validate_real.py` (real photos, run from the chess-bot-pieces root), `acc_curve.py` (measured accuracy vs elevation).
6. `figs.py`, `figs2.py`, `deck.py` build the feh deck in `results/pieces/camera/feh/`. `geom.py` holds the world frame (Kripner's) and assumptions.

## Parked arm and camera side (rest pose, issue #68)

Rule: **if a robot's natural fold is ever hidden by the overhead camera, put the camera on the side that keeps the fold clear.** The overhead camera stands behind and to the side of robot 0 (lens to its right), so a tall parked arm of that robot can hide the near ranks; the parking poses of `ik_chess/ik_chess/assets/imaging_poses.json` are searched against this camera pose (`overhead_pose()`), with 0 hidden board / border / piece-volume points as a hard constraint. Mirroring the lens offset to the other side of the robot is the lever if a fold is hidden; real robot-vs-robot play can add a second camera (the first rotated 180 deg about the board centre, behind the other robot; a point is then hidden only if both cameras lose it). As of 2026-11-18 both robots fold naturally with the standard single camera, once `Skills.go_home` can return along arcs (the folded arm's direct joint-space return sweeps the gripper through the board slab; the IK planner now also tries the reversed `leave_home` arcs). Details and numbers: [ik_chess/docs/REST_POSE.md](../../../ik_chess/docs/REST_POSE.md).

## Results & presentation

- Deck (committed, 19 slides, overview `00_overview_answer.png`): [results/pieces/camera/feh/](../../../results/pieces/camera/feh/); open it with `cd results/pieces/camera/feh && feh --caption-path captions --scale-down --auto-zoom -g 2300x1450 --sort name *.png`.
- Numbers: [RESULTS.md](../../../RESULTS.md), entries "Diagonal-camera pose" and "Overhead camera placement by simulation".
- Issue [#20](https://github.com/flhkl1/chess-bot/issues/20), PR #23 (merged).
- Related: [board geometry from two cameras](../../../docs/board_geometry.md) (calibrates the diagonal camera placed here), [wrist probe](../probe/README.md), [arm choice](../../robot/arms/README.md) (the arm this study assumes).
- All decks: [docs/PRESENTATIONS.md](../../../docs/PRESENTATIONS.md). Project index: [README](../../../README.md#subprojects).
