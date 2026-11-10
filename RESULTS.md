# Results log
One entry per experiment, newest first. Every number in the proposal must trace back to an entry here.

Template:
```
## YYYY-MM-DD: <experiment>
Code: src/... @ <commit or date> · Data: ... · Command: ...
Result: <table / numbers>
Notes: what broke, what's next
```

## 2026-11-09: Automatic stage marks for our own demos (src/policy/prepare_demos.py)
Code: `auto_marks`, `fit_board_pose` · Data: Kripner's simulated demos (8, seed 7000, true marks) and his 261 real teleoperated king moves
(`Kripi/so101-chess-king-moves-real`, data/ tables only, his marks).

The trainer needs 5 stage marks per episode. Kripner's sim finds them from where the piece is; a real recording only has the joints
and the gripper command, so the same rules run on the FK fingertip and a held-piece estimate (TCP + grasp height along the approach
axis: 5.5 mm mean error vs the true king position in sim).

| Data | Board pose used | Marked | \|error\| frames at 30 fps, median / p90 (pick, transport, place, home) |
|---|---|---|---|
| sim, 8 demos | nominal | 8/8 | mean 0.8, 1.2, 5.2, 2.4 |
| real (Kripner), 260 demos with marks | nominal | 104/260 | |
| real (Kripner), 260 demos with marks | fitted from the demos | **250/260** | 2/5, 0/2, 4/15, 7/23 |

Notes: on the real arm, FK puts the TCP ~28 mm (median) from the nominal source square when the jaw closes, so absolute square tests
fail. Fitting the board pose to where the jaw closes and opens (least squares, x/y/yaw) absorbs that: it found x -19.5 mm,
y 228.6 mm, yaw 4.3 deg for Kripner's arm, close to his touch calibration (yaw 5.6 deg). prepare_demos fits it on every dataset.

## 2026-11-09: π0.5 fine-tune on 300 simulated king moves (pi05_king_reach_v1)
Code: Kripner's `chess.train.finetune_real` via src/policy/train_pi05.ipynb (Jack, Colab) · Data: `local/king_reach`, 395 sim demos
(seed 7000, his randomized expert), 300 train / 30 val · log: `My Drive/chess_pi05/pi05_king_reach_v1/train.log`.

`lerobot/pi05_base`, 6,400 steps (1.31 epochs, effective batch 32), top 10 VLM layers unfrozen (paper: 18), cosine LR, ~10 h.

| val (30 held-out sim demos) | step 250 | step 3,000 | step 6,250 |
|---|---|---|---|
| flow loss | 0.328 | 0.143 | 0.131 |
| fingertip error, whole 50-action chunk (mm) | 90.0 | 35.6 | 32.6 |
| same, fingertip within 5 cm of the board (mm) | 88.4 | 24.1 | 22.1 |
| jaw gap error (mm) | 11.8 | 4.3 | 3.7 |
| stage accuracy | 68% | 86% | 87% |

Notes: validation flattened by ~step 3,000 while train loss kept falling to ~0.08. These are open-loop offline scores; the closed-loop
sim eval was started but wrote nothing (`evals/` on Drive is empty): issue #2.

## 2026-11-07: Decomposed move with scripted skills over a board-pose grid (reference for E3)
Code: src/policy/eval_moved.py, src/sim/moved_board.py · Command: `.venv-sim/bin/python src/policy/eval_moved.py --mode hybrid --skill scripted --pose-from {fixed,detected,true} --k 20` · Output: results/eval_moved_hybrid_scripted_*/

IK phases (hover over source, carry, return) aimed from a board pose; pick and place are Kripner's scripted skills started
at the hand-off hovers. 10 board offsets (unmoved, ±20 mm shifts, +40 mm, rotations of ±10°, 20°, a combined shift + -15°),
the first 20 moves of `easy_v1` at each, 200 trials per row:

| IK aims from | Unmoved board | Moved boards (9 poses) |
|---|---|---|
| Fixed (nominal) pose | 80% | **0%** |
| Detected pose | 80% | **79%** |
| True pose | 80% | **82%** |

Notes:
- Detected vs true: 158 vs 163 successes. 2 of 200 detections were wrong (one 154 mm, one 45 mm/18°); the rest is the
  scripted skills' noise.
- Fixed here: the detector sometimes returned a mirrored labelling (board centre right, a1 in the wrong corner, fitted yaw
  ~160-180° off). `moved_board.find_board` now keeps only labellings that fit a rigid board and takes the one closest to the
  usual orientation (a real board is never mirrored and stays within ±45° of its spot). That fixed 3 of the 5 bad poses.
- This is the reference E3 is compared against: same hand-offs, with π0.5 in place of the scripted pick/place.

## 2026-11-06: Experiment 1, moved board in Kripner's MuJoCo twin (scripted IK expert)
Code: src/sim/moved_board.py, src/board/detect.py · Command: `.venv-sim/bin/python src/sim/moved_board.py --trials 40` · Output: results/sim_moved_board/

40 trials, board shifted within ±40 mm and rotated within ±15°, one random king move each, Kripner's ground-truth grading:

| Arm aims from | Move success |
|---|---|
| Fixed (nominal) board pose, i.e. Kripner's hard-coded squares | 0% |
| Board pose detected from the overhead render | **80%** |
| True board pose (upper bound) | 78% |

Detector centre error: median 0.7 mm, max 0.8 mm (40/40 found). Detected matches true within the expert's run-to-run noise; the
remaining ~20% are the scripted grasp/place, not aim (the same expert scores 85% on the unmoved board).

Notes:
- Two sim bugs fixed along the way. (1) Board poses shifted more than ~12 mm toward the robot put the slab inside the shoulder
  link and jammed the arm (true-pose success looked like 52%); such poses are now redrawn (22 of 62 draws). (2) The detector
  accepted aliased 2-square-spaced grids from `findChessboardCornersSB` on clean renders (15/40 misses); it now tries several
  corner finders and scores each grid before accepting it. Synthetic regression 97% (was 95%).
- This tests aim only (the IK phases). Whether π0.5's pick/place survives a moved board is E3 (src/policy/eval_moved.py).

## 2026-11-06: Piece classifier (13 classes) on ChessReD2K (real photos)
Code: src/classifier/train.py (resnet18, ImageNet init) · Data: data/crops_chessred2k, official game-disjoint split (14/3/3 games) · Command: `train.py --task piece --arch resnet18 --epochs 20 --bs 256 --lr 1e-3` (Apple M5, MPS, ~3 min/epoch).

| split | squares | loss (plain CE) | square accuracy | boards with all 64 right |
|---|---|---|---|---|
| train | 92,288 | 0.00045 | 99.98% (last epoch, 20k-square probe) | |
| test (3 unseen games) | 19,584 | 0.0178 | **99.50%** | **79.4%** (0.32 wrong squares per board) |

Per-class test recall: empty 99.95%, pawns 99.9/99.6%, knights 94.6/95.3%, bishops 95.1/96.3%, rooks 98.6/99.1%, queens 98.1/94.9%, kings 98.7/98.7% (white/black).
Notes: training loss reaches ~0 while test loss stays at 0.018, so the model generalises to unseen games rather than only memorising. Weakest: knights, bishops, black queen. Only phone photos so far; our robot camera needs its own check.

## 2026-11-06: King check on Kripner's frames (detector + occupancy CNN, end to end)
Code: src/eval/kripner_king_check.py + per-episode re-crop (results/kripner_king_check/rows_v3.json) · Data: first and last frame of 44 successful Kripner episodes (every 6th) · Model: results/classifier_chessred_occ (ChessReD only, never saw Kripner's camera).
Grid = each episode's median confident detection. The arm parks over files g-h at the start and end of every episode, so those squares are reported separately.

| king on | frames | most-occupied square = king's square (moves.json) | king's square predicted occupied | false 'occupied' squares per frame |
|---|---|---|---|---|
| files a-f, crops extended toward rank 1 | 59 | **78.0%** | 52.5% | 0.08 |
| files a-f, crops extended toward rank 8 (ChessReD default) | 59 | 72.9% | 49.2% | 0.15 |
| files g-h (under the parked arm) | 29 | not scored | 37.9% | |

Notes: first version (every frame's own detection, all files) scored 38.6%: unreliable per-frame grids plus the arm. Crop direction matters: Kripner's camera faces White's side, so pieces lean toward rank 1 in the image. Remaining misses are mostly p(king) ~ 0: a domain gap (wooden board, small king, raw fisheye). **Next: fine-tune on Kripner crops labelled from moves.json (D3).**

## 2026-11-06: Occupancy CNN on ChessReD2K (real photos)
Code: src/classifier/train.py (resnet18, ImageNet init) · Data: data/crops_chessred2k (2,078 images x 64 crops, 48 px/square + 1 square of headroom), official game-disjoint split 14/3/3 games · Command: `train.py --task occupancy --arch resnet18 --epochs 8 --bs 256 --lr 1e-3` (Apple M5, MPS).

| split | squares | loss (plain CE) | square accuracy | boards with all 64 right |
|---|---|---|---|---|
| train | 92,288 | 0.00034 | 99.99% | |
| test (3 unseen games) | 19,584 | 0.00105 | **99.97%** | **98.0%** (300/306) |

Test errors: 2 empty squares called occupied, 4 occupied called empty. Curves: results/classifier_chessred_occ/history.json.

## 2026-11-06: Board detection on Kripner's overhead camera (real frames)
Code: src/board/eval_kripner.py, detect.py with rotation search + edge penalty · Data: 44 episodes (every 6th) x 5 frames, raw fisheye 1280x720, arm and king in view · Command: `eval_kripner.py --every 6 --frames 5 --fake 3`.
- Confident detection on 69.5% of frames; every episode had at least one confident frame.
- Within an episode (camera and board static): median corner jitter 3.9 px; p90 216 px (occasional wrong grid).
- Fake board moves on real frames (shift <= 2.5 squares, yaw <= 30 deg): square centres within 0.1 square in 56% (with last-known pose) / 50% (no prior); fixed-board assumption 0%.
Notes: the camera moved between Kripner's recording sessions, so his "fixed" board is not fixed in the image. Not yet undistorted: camera/camera_intrinsics_overhead.json in his repo has the fisheye calibration. Undistorting first is the obvious next step.

## 2026-11-06: Board detection on ChessReD2K (real phone photos, hand-labelled corners)
Code: src/board/eval_chessred.py, detect.py with rotation search + edge penalty · Data: 600 random images of ChessReD2K (seed 0); the detector was never tuned on ChessReD · Command: `eval_chessred.py --n 600 --workers 7` (1280 px input).
Success = max corner error <= 0.1 square on the board plane and grid not turned 90 deg (180 deg allowed: a bare board cannot tell a1 from h8).

| subset | n | success | square-centre error (squares, median) | max-corner error, px at 3072 (median) |
|---|---|---|---|---|
| all | 600 | 65.3% | 0.033 | 11.0 |
| detector says ok (75.5% of images) | 453 | **86.5%** | **0.027** | 9.4 |
| detector says not ok | 147 | 0% | | |

Failures: 90/600 grid turned 90 deg and shifted one square (keeps the colour pattern, hard to tell apart when pieces hide the board edge); the rest are low-score garbage the detector flags itself. Synthetic regression after the change: 95% (was 96%), median 0.44 mm. ChessReD is harder than our setup (handheld phones, oblique views from every side, full boards).

## 2026-11-06: Board detection under true board motion (synthetic)
Code: src/board/ (synth.py, detect.py, eval_moved_board.py) · Data: 300 rendered frames, 640x480, overhead camera tilted ~13°, 35 mm squares, board shifted up to ±100 mm and rotated up to ±45°, 1/3 empty, 1/3 start position, 1/3 random 8–24 pieces.
Command: `cd src/board && python eval_moved_board.py --mode synth --n 300 --out ../../results/board_synth`

Success = max corner error on the board plane <= 3.0 mm.

| subset | n | fixed-board ok | track-only ok | detect ok | detect err mm (median / p95) | detect err px (median) |
|---|---|---|---|---|---|---|
| all | 300 | 0% | 0% | 96% | 0.43 / 1.75 | 0.34 |
| pieces: empty | 100 | 0% | 1% | 100% | 0.34 / 0.38 | 0.27 |
| pieces: start | 100 | 0% | 0% | 96% | 0.61 / 1.84 | 0.46 |
| pieces: mid | 100 | 0% | 0% | 92% | 0.45 / 70.25 | 0.37 |
| |yaw| 0-10 deg | 67 | 0% | 1% | 93% | 0.43 / 4.42 | 0.34 |
| |yaw| 10-20 deg | 72 | 0% | 0% | 97% | 0.44 / 0.92 | 0.35 |
| |yaw| 20-30 deg | 60 | 0% | 0% | 97% | 0.43 / 1.78 | 0.33 |
| |yaw| 30-45 deg | 101 | 0% | 0% | 97% | 0.41 / 1.55 | 0.33 |
| |yaw| 45-90 deg | 0 | | | | | |
| shift 0-20 mm | 8 | 0% | 12% | 100% | 0.44 / 1.23 | 0.36 |
| shift 20-50 mm | 41 | 0% | 0% | 98% | 0.41 / 0.79 | 0.32 |
| shift 50-100 mm | 186 | 0% | 0% | 96% | 0.43 / 1.70 | 0.36 |
| shift 100-1000000000 mm | 65 | 0% | 0% | 94% | 0.41 / 3.10 | 0.32 |

Takeaways:
- Assuming a fixed board (what Kripner's IK phases do) fails on every moved trial, as expected. The detector recovers the pose at a **median of 0.43 mm / 0.34 px**.
- Empty board: 100% success, p95 0.38 mm. **So detect the board pose before each game (empty or start position)**, and track during the game.
- Failure mode (~4%): heavy piece occlusion + large move. Only a small sub-grid is visible, and global search picks a lattice offset of 2+ squares or a 90° turn. Some of these are flagged (low score); ~2% are confidently wrong. Planned fix: check the occupancy classifier output against the known game state, since a mislabeled board contradicts it.
- Synthetic only. The real test is ChessReD2K (B4) and Kripner frames with fake movement (B5).
- Speed: ~0.4–0.9 s/frame on CPU (global search dominates; tracking alone is ~0.05 s).

## 2026-11-06: Calibration, synthetic end to end (src/robot/test_calib.py)
**ChArUco intrinsics** (18 renders through a distorted lens, k1=-0.28): 16/18 images used, RMS 0.43 px, f 502 (true 500), k1 -0.291. k2 isn't well determined (it trades off with k1), which is normal and harmless for reprojection.

**Image → robot table plane** (homography from touch points; robot base rotated 90° and offset from the table), then detecting the board at 40 random poses (±80 mm, ±30°, start position):

| arm FK noise | touch-point LOO error | square-centre error in robot frame (median / p95 / max) | yaw error | detector failures |
|---|---|---|---|---|
| 0 mm | 1.17 mm | 0.54 / 0.97 / 1.56 mm | 0.04° | 2/40 |
| 1.5 mm | 2.55 mm | 1.51 / 5.13 / 10.6 mm | 0.27° | 2/40 |
| 3.0 mm | 4.77 mm | 1.99 / 4.50 / 8.03 mm | 1.05° | 4/40 |

Takeaways: the camera side is solved (sub-mm). **Arm FK accuracy dominates**, and 8 touch points let single bad points through (max ~10 mm on a 35 mm square). Use **12–16 touch points spread past where the board goes**, check the leave-one-out list, and re-touch outliers. The real number comes from the touch test with the repaired arm (R5).
