# 3-week plan: Fri Nov 6 → Fri Nov 27

Pace: startup hard. Jack does the hardware, accounts, GPU launches and decisions. Claude does the code, evals and write-up.
Calendar flags: **Wed Nov 11 is Veterans Day** (campus closed, so shops and labs may be too). **Thu Nov 26 is Thanksgiving.** Plan to have the results done by Wed Nov 25.

## Day 0: Fri Nov 6 (tonight)
Downloads running, wheels fetched, GPU requested, arm parts ordered, board pipeline v0 working on synthetic images.

## Week 1: Sat Nov 7 → Fri Nov 13: replicate offline, build perception
| Area | Deliverable | Exit criterion |
|---|---|---|
| Board pipeline | corners → H → warp → 64 crops on ChessReD2K + Kripner frames, with fake board movement | median corner error ≤ 3 px on ChessReD2K. Error-vs-rotation curve in RESULTS |
| Classifiers | occupancy CNN, then 13-class | occupancy ≥ 99% per square; 13-class per-square + per-board acc reported |
| Free labels | piece type per square from the recorded game moves in Kripner's episodes (if they're there) | labeled crops from Kripner's overhead camera |
| π0.5 | fine-tune running on cloud GPU with Kripner's data; offline fingertip error via FK | one eval number matching his ballpark |
| Sim | MuJoCo SO-101 + chessboard at a random pose + IK expert | an IK expert moving a piece between two squares at random board poses |
| Hardware | arm repaired, cameras mounted, ChArUco + hand-eye calibration done | board pose in the robot frame, error measured with a touch test (mm) |

## Week 2: Sat Nov 14 → Fri Nov 20: real robot, fixed board → moved board
- Replicate the phased system on our arm with the board fixed → **baseline move success rate** (≥ 20 moves).
- Plug the detected board pose into the IK hover targets + overhead crops.
- Test a grid of board poses with the **unchanged policy**: offsets of 0/3/6/10 cm × rotations of 0/10/20/30°. Run 5 moves per cell and log failures by phase (detect / IK approach / pick / place / verify).

## Week 3: Sat Nov 21 → Wed Nov 25 (+ buffer to Fri Nov 27): fix what broke, measure, write
- If wrist-view picks fail at large rotations: collect 200–400 teleop demos with varied board poses, then fine-tune again.
- Final table (README): seen vs. unseen poses, with/without detection. Piece-type accuracy on our camera.
- Stretch: sim pretraining with randomized boards. This is a bonus only, since Kripner found sim-only training transferred badly.
- Proposal rewrite with real numbers (`docs/`).

## Decision points
| When | Question | If no → |
|---|---|---|
| Tue Nov 10 | Do we have GPU access? | Colab Pro tonight. Don't wait on Savio. |
| Fri Nov 13 | Is the arm repaired and calibrated? | Weeks 2–3 move to sim + offline eval. The real robot slips one day for each day of delay. |
| Wed Nov 18 | Does the unchanged policy work at ≥ 10° / 6 cm? | Start collecting varied-board demos Thu Nov 19. |
| Sat Nov 21 | Is piece-type accuracy from the overhead camera good enough to play? | Fall back to move-tracking from a known start position. |

## Risks
- **Arm repair** is the critical path. Order parts tonight.
- **GPU queue.** Sort it out in the first two days.
- **FK/calibration error** on a cheap arm. The board pose in the robot frame will carry a few mm of error, so measure it and report it.
- **Look-alike pieces from above + arm occlusion.** Report per square. Move-tracking is the backup.
- **Sandbox limits** (no network, 3 GB RAM): wheels via `setup/`. Larger training goes on the Mac/Colab.

## Metrics (defined once, used everywhere)
- Corner error: px (image) and mm (board plane, via known square size)
- Board pose error in the robot frame: mm translation, degrees yaw (touch test on 4 corners)
- Occupancy / piece acc: per square and per board (all 64 correct)
- π0.5 offline: fingertip position error (mm) via FK on held-out episodes
- Move success: piece ends inside the target square, upright, no other piece disturbed
