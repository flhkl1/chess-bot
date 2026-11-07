# Results log
One entry per experiment, newest first. Every number in the proposal must trace back to an entry here.

Template:
```
## YYYY-MM-DD: <experiment>
Code: src/... @ <commit or date> · Data: ... · Command: ...
Result: <table / numbers>
Notes: what broke, what's next
```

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
