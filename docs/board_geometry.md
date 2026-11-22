# Measuring the board in the robot frame (two cameras)

Output: `board_model.json` (corners a1, h1, h8, a8 in mm in the robot base frame, square size, top-surface height, normal, yaw, uncertainty). The IK player reads it. Code: `src/robot/board_geometry.py`. Frame: mm, arm base at the origin, +Y toward the board, table z = 0.

Nothing here moves the robot except the touch steps, which you do by hand-jogging (the code never commands the arm).

## A. One-time setup (redo if a camera or the robot base moves)
1. **Mount both cameras rigidly** (clamp tight, tape the cable). The overhead camera stays as is. The diagonal camera must see the whole board from a corner direction at ~35-55 degrees elevation, and the arm at its rest pose must not hide the board. Fix focus (disable autofocus: a focus change changes the focal length).
2. **Intrinsics, per camera** (15-25 photos, board tilted, cover the frame corners and edges):
   `python src/robot/calib_charuco.py calibrate "photos/<cam>/*.jpg" --square_mm 30 --out calib/<cam>.json`. Accept it when RMS < 0.7 px. Print the board at 100 % scale and measure one square with calipers: the scale of everything comes from this number.
3. **Extrinsics (T_robot<-cam), both cameras at once.** Lay the ChArUco sheet flat on the table (z = 0 plus the sheet thickness, ~0.2 mm) where both cameras see it, ideally where the chess board will go. Do not move it between the steps.
   a. Take one photo with each camera (arm out of view).
   b. Jog the gripper tip onto >= 4 ChArUco inner corners spread over the sheet (the corners with the largest spread); record the arm FK x, y, z in mm for each (mark which corner id).
   c. `rigid_fit(board_xyz, touched_xyz)` gives board->robot (check the residual: it is the touch accuracy, expect 1-2 mm; re-touch outliers).
   d. For each camera: ChArUco corner pixels plus their robot-frame coordinates go to `camera_pose_from_points(K, dist, pts_robot, pts_px)` -> T_rc and RMS (< 1 px). Save per camera as json: `{"name": "overhead", "K": ..., "dist": ..., "T_rc": ..., "sigma_px": 1.0}`.
   Because both cameras are tied to the SAME touched board, a shared touch error moves both the same way and mostly cancels in the board fit.
4. **Board facts to record:** the board thickness in mm (calipers, the top surface above the table), and optionally the border width.

## B. Measure the board (every time the board is placed or moved; ~1 s)
1. Place the board anywhere both cameras see all four playing-area corners. Arm at rest, out of view.
2. Take one snapshot of each camera at the same time.
3. Corners: run the board finder (BoardNet + lattice refinement) per view, orient (a1 = the corner at file a rank 1, White's side, decided by the caller), giving 4 pixel corners per view in the order a1, h1, h8, a8.
4. `python src/robot/board_geometry.py --cams cams.json --corners corners.json --z <thickness> --thickness <thickness> --out board_model.json` (corners.json: `{"overhead": [[u,v],...4], "diagonal": [[u,v],...4]}`; use `null` for a view that is blocked: the single-view fallback is then used and `--z` is required).
   If the two views might have a different starting corner, call `resolve_corner_order` first.
5. Read the printed line: square size (expect the board's true size +- 0.3 mm), z (expect the thickness within ~1-2 mm), reprojection rms (< 2 px in each view). If the rms of one view is high, or the two views disagree, the model is not trusted (see C).

## C. Verification (do it after step A and any time something looks off)
- **Overlay:** project the fitted grid into both images (`Camera.project` of the 9x9 lattice points) and look: the lines must sit on the square edges in BOTH views. A one-pixel offset is normal.
- **Touch test (preferred):** command nothing automatically. Jog the gripper tip, by hand, onto the a1 and h8 corners (and one square centre, e.g. `square_center('e4')`), read FK, compare with the model. Pass: within 2 mm (corners) and 1.5 mm (centre); the piece-grasp tolerance of a 30 mm square is about +-5 mm.
- **Square-size sanity:** `square_mm` should equal the nominal size within 0.5 mm; if not, either the board is not the size you think, or the calibration scale is wrong (re-measure the ChArUco square).
- The fit reports `corner_sigma_mm` (detector noise only). Real error adds the calibration error, see RESULTS.md (Monte Carlo): about 2-3 mm with a good extrinsic calibration and 4-6 mm with a typical one, so verify by touch once. The fit's own sigma under-reports this.

## D. When to redo
| event | redo |
|---|---|
| board moved or bumped (even slightly) | B only |
| a different board (size, thickness) | B with the new thickness |
| a camera bumped, tilted, re-clamped, refocused, or its resolution changed | A.3 for that camera (A.2 too if refocused or the resolution changed), then verify |
| robot base moved or table shifted | A.3 for both |
| first run of the day if any doubt | overlay check (C) |
| one camera blocked during a snapshot | the fallback is automatic but trust it less (single-view error grows with the plane-height error; see RESULTS.md) |

## Results & presentation

- Deck (committed, 11 slides, overview `01_overview.png`): [results/board_geometry/feh/](../results/board_geometry/feh/); open it with `cd results/board_geometry/feh && feh --caption-path captions --scale-down --auto-zoom -g 2300x1450 --sort name *.png *.jpg`.
- Numbers: [RESULTS.md](../RESULTS.md), entry "BOARD GEOMETRY from two calibrated cameras".
- Issue [#35](https://github.com/flhkl1/chess-bot/issues/35), PR #37 (merged).
- Related: [camera placement](../src/pieces/camera/README.md) (where the diagonal camera goes), [arm choice](../src/robot/arms/README.md), the IK chess player that reads `board_model.json` (branch `ik-chess`, PR #33, in progress).
- All decks: [PRESENTATIONS.md](PRESENTATIONS.md). Project index: [README](../README.md#subprojects).
