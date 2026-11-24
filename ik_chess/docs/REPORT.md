# IK-only chess player in simulation: report

Status as of the last commit on `ik-chess` (issue #28, PR #33). Numbers come from `results/ik_chess/` (eval jsonl, logs, tables).
Planner API (stable, used by the real-arm runner `ik_chess/real/`): `layout_for(square, arm, border=, two_robots=, robot_white=)`,
`SimWorld(layout, arm=)`, `Skills(world, k)` (`pick`, `place`, `press`, `go_home`, `reachable`), `Player(world, skills, mode, refiner)`
(`reset(board)`, `play(board, move)` -> `MoveResult`, `play_with_retries`), `Layout.to_board_model / from_board_model`.

## Status list (update this first)
- [x] Arms by the user's names: `short` (stock, default, all-green board 30 mm), `extended` (+50/+50, 40 mm), `long` (+140/+150, FINAL, 57 mm,
      shoulder lift >= -57 deg, shoulder gravity spring as a MuJoCo tendon), parametric `ext:dU,dF`. Reach gate `ik_chess/reach.py` (<= 15 deg tilt).
- [x] Layout: border 15-50 mm (+ optional raised lip), pan axis >= max(100 mm, border + 50 mm) from the playing area for the long arm, trays per robot and clock
      outside the border, clock parallel to the board's side edge with each player's button at that player's end (display outward).
- [x] Two robots, one shared clock, each arm presses its OWN button after every move (tested for all three arms, both robots).
- [x] Move types (long arm, 57 mm, oracle probes): normal, capture, O-O, O-O-O (rook first), en passant, promotion; real asymmetric knights.
- [x] Smooth motion: Bezier arcs with vertical end tangents + minimum-jerk timing (reference-simulator style), segments merged (no stop except
      look / grasp / release / press), every segment checked with inverse dynamics (80 % of the 2.94 N.m stall, spring included) and stretched only when needed.
- [x] Wrist-camera locator (analysis by synthesis, no ground truth), hand-eye perturbation, adjust behaviour, retries with other grasp headings / narrower jaws.
- [x] Overhead camera from the camera agent's `overhead_pose()` (whole board + border in frame for every size), parking ("imaging") poses with 0 % hidden squares.
- [x] Resumable, dibs-friendly game runner (`scripts/play_game.py`), PGN verified with python-chess, trace with ctrl / torque / planned paths for the viewer.
- [ ] AlphaZero vs Stockfish 8 full game video (HQ 1920x1080, time-lapse, GIF): sim under dibs, render on EGL; the final video also waits for the rest-pose agent's pose.
- [ ] Eval with the final motion / layout (jobs 661-667 queued behind RAM-starved dibs); the tables below are the earlier batch.
- [ ] Overhead perception in the loop: only the classical sim detector exists (see "Honest flags").

## Motion (before / after, e7e5 + clock press + return to the parking pose)
| | polyline planner (stock arm, old) | polyline + torque limit (long) | Bezier + min-jerk + torque (long, spring) |
|---|---|---|---|
| time per move | 18.5 s | 10.8 s | about 9.3 s |
| peak commanded joint speed | 1.5 rad/s | 3.4 rad/s | 3.3 rad/s |
| peak torque / stall | not modelled | 0.78 | <= 0.8 by construction |
The reference simulator moves in 2-3 s because it ignores servo torque. On the long arm the minimum-jerk arcs would be T0 = 1.0-1.4 s, but the
inverse dynamics (0.9 kg arm, 2.94 N.m) stretch them to 1.8-3 s: the long arm is torque-limited, not planning-limited. Files: `results/ik_chess/baseline_motion.json`,
`motion_new_e7e5_extended.json`, `scripts/motion_stats.py`.

## Grasp checks at the final long preset (real piece meshes)
All 32 pieces of ranks 1, 2, 7, 8 plan collision-free at 0 deg tilt with the pan axis 85-100 mm out (kings included); at 75 mm the two kings fail.
c7c5, d7d5, e7e5, f7f5 execute with 1.5-2.2 mm error, no knocks (`results/ik_chess/verify_start_long_*.log`). The mesh planner turns the jaw axis along the
file to straddle each pawn between its neighbours.

## Evaluation (first-try success; random mid-game positions, rare move types oversampled, pieces offset up to 25 % of a square, random yaw)
See `results/ik_chess/eval_summary.md` (with 95 % Wilson intervals and failures by phase). Headline (before the final motion / layout fixes):
extended arm 40 mm: oracle 90 %, square-centre only 30 %, wrist 57 %, wrist + adjust 60 %; short arm 30 mm: 65 / 35 / 52 / 38 %. The wrist camera cuts the median
placement error from about 7 mm to about 2 mm. Failures are planning failures (tall piece next to the base, far rank) far more often than knocks (0-2 per 20-40 trials).
Hand-eye error of 2 deg / 2 mm roughly halves the wrist benefit, so the hand-eye calibration step stays mandatory (REAL_ROBOT.md).
Retries (`--retries 3`) restore the pre-move state and try other grasp headings and a narrower jaw; reported separately from first-try success.

## Findings
- Near-base geometry decides everything: tall pieces next to the base need a larger base distance (kings fail at 75 mm, fine at >= 85 mm); the far rank needs the all-green arm length.
- The sim servo needs velocity feed-forward `ctrl = q + (kv/kp) qdot` to track; without it tracking error reached 1.5 rad and the arm swept through pieces.
- Collision checks must use the densified joint path, not only the IK waypoints.
- Lighting was too bright: light squares saturated to white and the white-piece mask could not tell them from pieces; with softer light the locator reaches 0.4 mm.
- A heavy king slipped out of the jaws when the jaw stall was not detected (squeeze command lost): fixed. A rook carried past the tall king next to the base has no feasible path:
  castling now moves the rook first.
- Piece yaw is invisible for lathe pieces; knights use the real mesh (head facing the opponent), collision = convex hulls of 5 mm slabs.

## Honest flags (shortcuts)
- `mode="oracle"` reads true piece poses (upper bound; flagged in every table).
- Collision geometry uses the true piece poses (a real system would use perceived ones).
- Overhead perception: the learned classifier of `src/pieces` needs a checkpoint that is not in the repository; the sim uses ground-truth occupancy and the board model
  generated from the scene (`Layout.to_board_model`), schema of PR #37.
- Held-piece pose in the hand is believed (piece pressed against the fixed pad) in nowrist / wrist modes; oracle uses the truth.
- The shoulder spring is in the sim as a tendon but the printed post / eye geometry is the arm agent's design, not independently verified here.
