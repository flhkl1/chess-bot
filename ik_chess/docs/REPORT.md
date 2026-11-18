# IK-only chess player in simulation: report (work in progress)

Status as of the last commit on `ik-chess`; numbers below are from single trials unless a table says otherwise.
Planner API (stable, used by the real-arm runner `ik_chess/real/`): `layout_for(square, "extended", two_robots=, robot_white=)`,
`SimWorld(layout, arm=)`, `Skills(world, k)` (`pick`, `place`, `press`, `go_home`, `reachable`), `Player(world, skills, mode, refiner)`
(`reset(board)`, `play(board, move)` -> `MoveResult`), `Layout.to_board_model / from_board_model`.

## Status list (update this first)
- [x] Scene: parametrised board (square, border, thickness, colour style), 32 pieces + 2 spare queens, per-robot graveyard trays, clock
      with 2 buttons (size, placement parametrised), overhead / diagonal / 3-quarter cameras, 1 or 2 arms (`robots` in `Layout`).
- [x] Extended SO-101 as default (stock selectable): near edge 80 mm from the pan axis, trays and clock between, HOME and ready poses.
- [x] Move types (oracle, 1 trial each, extended arm, 40 mm squares): normal, capture, castling both sides, en passant, promotion OK;
      promotion-with-capture failed once (far rank, 0.4-0.8 mm clearance, relaxed tier added, re-test pending).
- [x] Clock pressed after every move with button-depth feedback; arm returns home.
- [x] Smooth time-parameterised motion (`traj.py`): see "Motion".
- [x] Reach gate <= 15 deg tilt for all squares (`reach.py`), max tilt per move recorded.
- [x] Wrist locator (`vision.py`), hand-eye perturbation, adjust behaviour (`Player.maybe_adjust`) implemented; statistics pending.
- [x] Real Staunton mesh piece sets (profiles in `assets/mesh_profiles.json`), parametric sets, board styles, clock sizes.
- [ ] Opera Game with two arms, full video (script `scripts/opera_game.py`; first oracle run stopped at ply 9 of 33, Qxf3).
- [ ] Eval at scale (`scripts/eval_sim.py`), with/without wrist, perturbed camera, adjust statistics.
- [ ] Demo videos (`scripts/make_demos.py`), feh deck, RESULTS.md entry final numbers.
- [ ] Overhead perception: classical detector only (see "Honest flags"); not yet wired into the planner.

## Motion (before / after, e7e5 + clock + home)
| | before (stock arm, polyline + smoothstep) | after (extended arm, `traj.retime`) |
|---|---|---|
| time per move | 18.5 s (no home trip) | 10.8 s (incl. return home) |
| peak commanded joint speed | 1.5 rad/s | 3.4 rad/s (limit, 12 V STS3215 derated) |
| standing still (share of ticks) | 12.8 % | 5.8 % |
| peak commanded accel | 85 rad/s^2 (spikes at waypoint joins) | 65 rad/s^2 (limit 40-100 per joint) |
Slow (25 % speed) only where the TCP is within ~65 mm of the board near the pieces; deferred retreats blend into the next transport.
Files: `results/ik_chess/baseline_motion.json`, `results/ik_chess/motion_new_e7e5_extended.json`.

## Findings
- Near-base geometry decides everything for the extended arm: the board's near edge must be >= ~78 mm from the pan axis (shoulder
  housing vs slab, upper arm over the back rank), while the far rank needs <= 15 deg tilt (gate fails beyond ~96 mm at 40 mm squares).
- Sim servo (STS3215 model, kp 998, kv 2.7) needs velocity feed-forward `ctrl = q + (kv/kp) qdot` to track; without it tracking error
  reached 1.5 rad and the arm swept through pieces.
- Collision checks must use the densified joint path (the arm sweeps between IK waypoints); checking waypoints only missed collisions.
- The wrist-camera locator reaches 0.9 mm (calibrated camera) but a 3 deg / 3 mm hand-eye error makes it worse (9 mm): hand-eye
  calibration is mandatory (REAL_ROBOT.md); the refinement is gated by its fit score.
- Piece yaw is not observable for rotationally symmetric lathe pieces; the gripper picks its own heading, so yaw affects nothing there.

## Honest flags (shortcuts)
- `mode="oracle"` reads true piece poses (upper bound; flagged in every table).
- Overhead perception: the learned square classifier of `src/pieces` needs a checkpoint that is not in the repository and was trained
  on real photos; the sim uses ground-truth occupancy through `Layout.to_board_model` (generated from the scene) unless stated.
- The held-piece pose in the hand is believed (piece pressed against the fixed pad) in nowrist/wrist modes; oracle uses the truth.
- Board model for the sim is generated from the scene (`Layout.to_board_model`), schema of PR #37 / `src/robot/board_geometry.py`.
