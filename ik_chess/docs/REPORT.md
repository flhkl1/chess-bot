# IK-only chess player: report (work in progress)

## What works (measured)
- Sim scene: parametrised board and pieces, trays, clock, two cameras, stock and extended arm variants.
- Collision-checked pick and place with random piece offsets (uniform up to 25% of a square per axis, random yaw):
  black pawn e7 to e5 in the full start position, placement error 1.4 mm, no other piece displaced more than 5 mm or
  tilted more than 10 deg (`demos/pick_place_e7e5.mp4`).
- Clock press with button-depth feedback (both buttons) on the stock arm.
- Promotion (a2a1q: pawn to graveyard, spare queen to a1) succeeded on the stock arm, 4.8 mm placement error.
- Single-trial probes of the other move types on the STOCK arm with the 30.9 mm board (oracle positions): the capture
  failed because the first graveyard slot is out of reach (plan_place IK), castling e8g8 failed because e8 (next to the
  base) is unreachable, en passant moved the pieces but the target check failed (not investigated). These are 1 trial
  each, not statistics.

## Findings
- Stock arm reach: ranks 1-2 need an approach tilt of 20-40 deg, d8/e8 are unreachable at height; extended arm (#31)
  reaches every square of the 30.9 mm board at tilt <= 10 deg (tilt-0 reachability test at 50 mm TCP height).
- The SO-101 gripper is asymmetric (fixed pad at the TCP): a 180 deg jaw flip in the IK put the fixed jaw through the
  target piece. Fixed.
- Grasp heights were tuned per piece type on a lone piece; neighbour clearance on the 30.9 mm board is 1-3 mm.

## Not done yet (honest list)
Wrist-camera refinement and its perturbed-pose test; overhead-camera perception in sim; the adjust behaviour;
trajectory smoothing/speed-up; the two-robot famous game; the multi-game metrics table (the harness
`scripts/eval_sim.py` exists but has not been run at scale); the other demo videos; real-robot integration code and
the dry-run/slow modes; piece/board/clock diversity; the extended arm layout (the spare queen is knocked at start and
the ready pose needs redoing); Stockfish games. See issue #28 for the tracking list.
