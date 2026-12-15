# Calibration review: 2026-11-21, 12-03 and 12-05/06 (long arm, refs #407)

**Snapshot as of 2026-12-06 ~10:00 UTC.** It was written from the git history and #439 up to then. Several of its points were
overtaken on 12-07 to 12-09; see [What changed after this snapshot](#what-changed-after-this-snapshot) before acting on any of them.
This is a desk review: nothing here was run on the arm.

## Criteria

A calibration is judged on four properties:
1. **Observable:** the data moves each parameter on its own, so no two parameters trade against each other.
2. **Same load state as operation:** powered, spring as in use. The plastic links bend under load.
3. **Covers the workspace used:** a fit interpolates; it does not extrapolate.
4. **Validated:** held-out data, and the acceptance gates are enforced.

## The three sessions

| | 11-21 (stock arm) | 12-03 (long arm, 27 mm board) | 12-05/06 (42 mm board) |
|---|---|---|---|
| Lens intrinsics | ChArUco, 0.33 / 0.47 / 0.37 px (overhead / side / wrist) | reused from 11-21 | new NexiGo side camera: none (`cam_diagonal` null) |
| Fixed cameras | sheet + 10 limp hand-guided touches: 3.9 mm rms, leave-one-out median 5.0 mm | PnP on the empty board: 0.88 / 1.11 px (`pose_fixed_cams.py`) | overhead not posed (OpenCV's chessboard finder finds no corners on the wooden board) |
| Board + joint offsets | sequential fits, then one rigid 26.6 mm / 5.9 deg correction | 10 teleop touches (powered), then a joint 17-parameter fit (`fit_kinematics.py`, 16099204): 10.7 -> 2.6 px | 4 hand-guided limp touches, Kabsch only (joint residuals kept): 7.3 mm rms, sides -9..+13 mm off a square (0b493a1d) |
| Wrist hand-eye | 50 arm-driven views: 6.39 px / 2.78 mm. The 3 px / 2.5 mm gate was NOT met and it was applied anyway | not refitted: the 11-21 mount times the 12-03 mount correction (the file still says `"arm": "stock"`) | inherited |
| TCP | not calibrated | `dtool` +4.6 mm only (unobservable from the camera); `jaw_shift` 4.5 mm | — |

What improved from 11-21 to 12-03: a joint camera-plus-touch fit instead of sequential rigid corrections; powered touches;
Andrew's held-out validation (`validate_fit.py`, draft PR #461). On 12-05 the 42 mm board fit kept the joint residuals instead
of refitting them from 4 touches, as #439 advised.

## The main finding: one weak term, patched four times

Four steady offsets of 5-13 mm, each patched downstream instead of fixed in the model:

| Patch | Size | Where |
|---|---|---|
| wrist-aim bias | +6.3 mm along the jaw, +12.5 mm across | `calib/wrist_aim_long.json` (e0ec5525) |
| landing map | mean (+1.8, -10.4) mm, sd (2.5, 1.0), 14 squares on ranks 4-6 | `calib/landing_long.json` (27 mm board only) |
| closed-loop TCP bias | (0, 5, -8) mm | Yuan's `--tcp-bias-mm` (a763d4d9) |
| wrist lattice vs touched board | (-4.3, -9.6) mm on 27 mm; (+10.5, +5.5) mm on 42 mm | 6895416e, 0b493a1d |

The landing map is measured by the overhead camera, so it may also hold board-registration error (bug 7 below).

From the wrist camera at height $h$, the lateral error is roughly $e(h) \approx t_\perp + h\,\delta\theta$. Jack reports that the
wrist-aim bias is the same from 65 to 110 mm, so the translation term dominates. That is the mount translation or the TCP point.
These are exactly the terms `validate_fit.py` found weakly pinned: mount translation 25-35 % pinned by the camera (data-only sd
6-10 mm), `dtool` unobservable. Yuan's loop shows the same from the other side. Camera and jaws ride on one body, so

$$T_{c \to t} = \big(F(q+\delta)\,M\big)^{-1} F(q+\delta)\,G = M^{-1} G,$$

where the joint offsets $\delta$ cancel. The loop depends only on the mount $M$ and the TCP $G$, and it still needed an 8 mm patch.

## Regressions

1. **Limp, hand-guided touches returned on 12-05.** 11-21 had shown that hand forces bend the links: the hand-held hand-eye fits
   came out at 34-36 px.
2. **Extrapolation.** The 12-03 fit covered 311-534 mm from the pan axis; the 42 mm board spans 341-674 mm. Yuan measured the
   droop growing with the reach squared.
3. **Run state differs from calibration state.** Spring-off runs droop 24-32 mm, against 7 mm with the spring on (Yuan,
   a763d4d9).
4. **Fixed cameras went from calibrated (12-03) to uncalibrated (12-05)**, so no overhead landing measurement and no landing map
   on the new board.
5. **The planned measurements were not taken before the board switch:** the 12-04 pose plan (extra heights, tilted looks, 8
   look-then-touch pairs) and the 18-square two-height sweep.
6. **Gates are not enforced in code** (the 6.39 px mount was carried forward).
7. **Bug (checked):** `fit_kinematics.py --write` updated `corners_mm` but left `center_mm` and `top_surface_z_mm` at their
   earlier values. `layout_from_board_model` reads those, so the 12-03 fit's ~4.6 mm board shift never reached the planner, while
   its joint and mount changes did. The 12-05 42 mm board file is consistent. The script bug remains on the long-arm branch.

## Suggested next steps (as of 12-06)

1. Measure camera-to-jaw directly: look-then-touch pairs and pawn-between-the-jaws looks at 2-3 heights and with tilt. Refit the
   mount and TCP; enforce 3 px / 2.5 mm; then drop the wrist-aim and `--tcp-bias` patches.
2. Run the two-height sweep on the 42 mm board, far ranks included, powered, spring on. Fix `--write` first.
3. Model compliance: $p = F\big(q + \delta + C\,\tau_g(q)\big)$. The sag feed-forward refit explains almost nothing ($R^2 = 0.03$,
   3354259f).
4. Pose the overhead camera on the wooden board (ChArUco sheet laid on it, or Yuan's board-corner model); calibrate the NexiGo's
   lens.

## Yuan, 2026-12-06

One commit, `a763d4d9` on `closed-loop-wrist` (02:21 PST). It records that night's runs, made on the 0b493a1d runner (12-05 22:53):
4 of 17 attempts were complete pick-and-places. Final pawn position by the loop's own look: 6-17 mm from the square centre (not
measured independently). Its README calls the hand-eye "nominal, never calibrated on this rig". The loop actually loads
`calib/wrist_hand_eye_long.json`, which is the 11-21 stock-arm fit plus the 12-03 correction, so the point mostly stands.

## What changed after this snapshot

From #439, not re-verified here:
- **12-07 ~14:50 PST (PR #544, `docs/NIGHT_20261207.md`):** joint residuals, hand-eye and board model were refitted from an
  overnight sweep (`fit_overnight.py --flat --board-top-mm 26.8`).
  - The 31 mm sag is now in the kinematics, which addresses step 3 in part.
  - Ruler holds at e5, a8, h8, a1 and h1 read x/y [0, 0]. Rank 1 still hangs ~10 mm low (shoulder-lift compliance ~0.018 rad/Nm).
  - The fixed-camera poses and the grip table are stale. Regression 5 is therefore partly overtaken.
- **12-08 (`docs/DEC8.md`):**
  - A 13-look wrist-mount fit gave a translation of [1.1, 11.9, 3.0] mm, but with 11.9 mm rms per-look spread, so it was not used.
  - The loop ran with `--tcp-bias-mm=3.5,2.9,0 --grasp-bias-mm=0,0,-8.5`.
  - The main finding (an unpinned mount/TCP translation) still held then.
- **12-09:** main/wristcal is building `scripts/long_arm/wrist_calib.py collect | fit | check` (#602), which is step 1.
