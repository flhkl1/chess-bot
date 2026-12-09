# Proposed calibration, 2026-12-07 overnight (#542): NOT live

> **Superseded on 12-07 afternoon by `../flat_top/proposed/`.** This board file moved only `corners_mm`, which the planner ignores. See that README.

From `scripts/long_arm/overnight/fit_overnight.py` (base model: joint offsets, camera mount, board pose, jaw tip), fit to 135 wrist-camera looks and
Jack's 14 powered ruler holds. Results: `../fit_overnight.json`; write-up: `docs/NIGHT_20261207.md`, item 4.

- **Apply all three files together, or none.** The fit's parameters trade off against each other: the joint offsets, the board's height and tilt, and the jaw tip.
  - Only the set predicts the arm; one file on its own makes things worse.
  - For example, this board model alone puts the rank-8 corners 23–31 mm lower.
- To apply: copy the three files over `calib/joint_residual_long.json`, `calib/wrist_hand_eye_long.json` and `calib/board_model_long.json` (keep the old ones).
- Then, before playing:
  1. re-fit `setup.home_floor` in `calib/ik_real_long.json` (the sag was fitted on the current FK);
  2. ruler holds at a1, h1, a8, h8 and e5 (`scripts/long_arm/hold_at.py`);
  3. a pawn place test on e5.
- The fit with the link lengths free (`../variants/fit_links_hinge.json`) predicts better (4.3 mm against 4.8 mm held out). Its files are not here: they also need the arm's link lengths changed in the model (`"arm"`). Measure the links first.
