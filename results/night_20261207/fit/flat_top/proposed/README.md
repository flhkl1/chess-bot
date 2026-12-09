# Proposed calibration, 12-07 afternoon (#542): flat board at the measured height. NOT live

**This set replaces `../../proposed/`.** The overnight board file there moved only `corners_mm`, and the planner reads `center_mm` / `files_dir` / `ranks_dir` / `top_surface_z_mm`, so for planning it was a no-op.

How it was made: `fit_overnight.py --reuse ../looks_labelled.json --holds ../holds_input.json --flat --board-top-mm 26.8`
- `--flat`: no tilt. A tilted board would also plan (`boardlayout._tilt_layout`); the flat fit is the one pinned to the measured height.
- `--board-top-mm 26.8`: Jack measured the board at 25 mm on the table that carries the base; the table is 1.8 mm in the arm frame.

**Fit quality.**

| | this set | free overnight fit |
|---|---|---|
| held-out camera | 5.5 mm / 1.67° | 4.8 mm / 1.26° (tilted 4.5°, so not usable) |
| ruler holds, leave-one-out | 5.3 mm rms (max 8.5) | 4.8 mm rms |

**What the set says.**
- Joint offsets: lift +0.7°, elbow +6.1°, wrist flex −3.1°, roll +1.1°.
- The board is 16–22 mm nearer the base than the live model, with its top at 26.8 mm (live: 57.5).
- The jaw tip is −4.7 mm along the gripper, against the CAD's −6.3 mm. No file carries it; the runner keeps the CAD's.

**Twin, with the rig config pointed at these three files:** 14 of 14 test moves plan:
- every white back-rank piece, h1 rook included (live calibration: 3 of 8);
- every black back-rank piece;
- the queen e5g7.

**To apply:**
1. Copy all three over `calib/joint_residual_long.json`, `calib/wrist_hand_eye_long.json` and `calib/board_model_long.json` (keep the old ones).
2. Re-fit `setup.home_floor`: the live sag was fitted on the old FK and is mostly the 31 mm this set removes.
3. Ruler holds at a1, h1, a8, h8 and e5 (`scripts/long_arm/hold_at.py`).
4. A real move per rank-1 piece.
