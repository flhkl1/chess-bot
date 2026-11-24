# Camera placement (issues #20, #35)

## Overhead camera placement algorithm (`overhead_pose.py`)

The overhead camera stays "around Kripner's overhead position" (lens behind the robot side, 57 deg elevation at the board centre, lens about 29 deg to the robot's
right of the base-to-board line) but is moved so that the WHOLE board, border included, is in the frame for any square size, border, board thickness, arm preset and base distance.
Function and CLI, numpy only (the arm keep-out additionally needs scipy and, for `arm=`, the Kripner checkout under `third_party/vla-chess`):

```python
from overhead_pose import overhead_pose, default_board_model
bm  = default_board_model(square_mm=45, border_mm=25, arm="extended")   # or json.load(open("board_model.json")) from src/robot/board_geometry.py
out = overhead_pose(bm, arm="extended", base_xy=(0, 0))                  # arm: short | extended | long (src/robot/arms/make_arm.py presets)
out["eye_mm"], out["look_at_mm"], out["tilt_deg"], out["fovy_deg"], out["mount"]["text"], out["checks"], out["tradeoffs"]
```
```bash
python src/pieces/camera/overhead_pose.py --square 45 --border 25 --arm extended [--board-model board_model.json] [--base-dist 70] [--json out.json]
```
Frame: robot frame of `board_geometry.py`, origin on the shoulder-pan axis (Kripner's world frame has its origin 38.8 mm behind it), +x robot's right, +y toward the board, table z = 0.

Inputs: board model (square size, border, thickness, corners), arm preset, base placement (default pan axis to playing area = `layout.recommended_gap`: 100 mm for borders up to 40 mm, 113 mm for 41-51 mm, extended and long; short 75 mm = Kripner's 114 mm from his base origin), intrinsics
(default 74.9 deg HFOV, 1280x720), keep-out: `keepout_regions` (clock, trays, mm rectangles), `keepout_points` (any arm swept volume), `occluder_points` or `imaging_q` (the arm in its IMAGING pose;
defaults are the IK agent's `ik_chess/assets/imaging_poses.json`: pan -1.9 rad, the arm parked sideways), `include_points` (anything else that must be in frame).

Per-layout parked poses: `overhead_pose.py --imaging-poses ik_chess/ik_chess/assets/imaging_poses.json --arm ext:140,150` reads the IK/rest-pose agent's pose for that layout (key `arm|square|border`, robot 0); `--arm ext:U,F` builds a custom arm with make_arm. The default imaging poses (a 520 mm tower, conservative) remain the fallback; the new low sideways rest poses (PR 70) keep the stand and lens far from the arm, so they do not move the camera, only shorten the pole setback.

Hard rules: the outer edge of the border and the slab at least 5% inside the frame; the king-height volume over the playing area inside; at least 40 px per square (the smallest, farthest square);
lens at least 60 mm and the stand (pole and boom) at least 50 mm from the arm's working volume; lens height at most 700 mm; no square hidden by the arm in its imaging pose (squares whose piece column is covered).
Soft: stay close to Kripner's view (elevation 57.2 deg, offset 29.3 deg, no extra dolly) and keep every square's viewing elevation in 45-60 deg (the measured accuracy peaks at 35-50 deg; the near squares
are always steeper). Anything it cannot meet is printed as `TRADE-OFF` and returned in `out["tradeoffs"]`. The trays and clock are not required to be in frame (the wrist camera and the arm state verify them); pass
`include_points` if you want them in view.

### Mounting table (border 25 mm; 10, 40 and 50 mm in `results/pieces/camera/overhead_validation.csv`)
| arm (gap to playing area) | square | lens (x, y, z) mm | tilt | stand setback | px/sq min | squares in 45-60 deg | lens to arm volume |
|---|---|---|---|---|---|---|---|
| short (75 mm) | 30.9 | (116, -51, 417) | 60 deg | 80 mm | 41 | 70% | 122 mm |
| short (75 mm) | 35 | (176, -36, 461) | 59 deg | 100 mm | 41 | 69% | 153 mm |
| short (75 mm) | 40 | (211, -66, 494) | 56 deg | 40 mm | 40 | 62% | 199 mm |
| short (75 mm) | 45 | (236, -83, 551) | 56 deg | 40 mm | 40 | 59% | 262 mm |
| short (75 mm) | 50 | (285, -10, 669) | 62 deg | 100 mm | 42 | 66% | 367 mm |
| short (75 mm) | 57 | (389, 31, 702) | 59 deg | 20 mm | 42 | 69% | 431 mm |
| extended (100 mm) | 30.9 | (116, -26, 417) | 60 deg | 120 mm | 41 | 70% | 70 mm |
| extended (100 mm) | 35 | (124, -27, 444) | 60 deg | 100 mm | 42 | 66% | 65 mm |
| extended (100 mm) | 40 | (140, -40, 496) | 59 deg | 80 mm | 43 | 66% | 84 mm |
| extended (100 mm) | 45 | (224, -40, 582) | 58 deg | 60 mm | 41 | 69% | 170 mm |
| extended (100 mm) | 50 | (246, -51, 635) | 60 deg | 40 mm | 42 | 69% | 218 mm |
| extended (100 mm) | 57 | (273, -61, 702) | 59 deg | 40 mm | 42 | 69% | 284 mm |
| long (100 mm) | 30.9 | (108, -8, 433) | 62 deg | 220 mm | 42 | 67% | 67 mm |
| long (100 mm) | 35 | (124, -27, 444) | 60 deg | 180 mm | 42 | 66% | 86 mm |
| long (100 mm) | 40 | (140, -40, 496) | 59 deg | 160 mm | 43 | 66% | 139 mm |
| long (100 mm) | 45 | (157, -56, 554) | 59 deg | 140 mm | 43 | 66% | 202 mm |
| long (100 mm) | 50 | (174, -73, 612) | 58 deg | 120 mm | 43 | 66% | 264 mm |
| long (100 mm) | 57 | (196, -92, 684) | 59 deg | 80 mm | 44 | 62% | 341 mm |

### How to mount (real robot)
1. Measure the board (square, border, thickness) and the pan-axis-to-playing-area distance; run the CLI above; it prints the lens position, tilt, where the pole goes and the pixel positions of the board corners.
2. Stand: table clamp + vertical pole + horizontal boom. Anti-tip (docs/ANTI_TIP.md): the arm is held down at the 4 corners of its 250x250 mm plate or on an 18 mm ply sheet with the board; keep the pole independent (desk-edge clamp behind the robot) or on the same sheet, NEVER on the 250 mm arm plate (about 0.6 kg pole, lever 0.7 m, 230 mm from the plate centre). For the long arm / 57 mm board the pole base is about 230 mm to the robot's right of the pan axis and 165 mm behind it. If the sheet carries the pole, it must extend at least 200 mm behind the pan axis (850 mm deep sheet per docs/ANTI_TIP.md) and 280 mm to its right, with its own screws, and: the pole base position printed by the CLI (setback behind the lens) must then lie on the platform or its extension, and the tilt of the platform adds to the camera tilt, so re-check the corner pixels. The official SO-ARM100 overhead mounts are one fixed pose (lens about 116 mm right, 392 mm up) and only fit Kripner's 30.9 mm board.
3. Lens at the printed (x, y, z); pole base at the printed setback behind the lens; tilt down by the printed angle; check the live undistorted view: border at least 5% inside, every square at least 40 px; fix focus.
4. Park the arm in its imaging pose and check no square is covered; hand-jog the arm over a1, h1, a8, h8, the clock and the tray: lens 60 mm and stand 50 mm clear.
5. Calibrate with ChArUco (#35): the calibration, not the numbers here, defines the exact pose. Detect the four playing-area corners once on the first snapshot and check them by eye: wide decorated borders broke the automatic detector on ChessQ (see the deck slide on wide borders).

Validation (72 configurations: squares 30.9, 35, 40, 45, 50, 57 mm x borders 10, 25, 40, 50 mm x arms short, extended, long; `overhead_pose_validate.py`): whole board plus border in frame in 72, squares hidden at the imaging pose in 0 configurations, at least 40 px per square in 71/72, mount height at most 700 mm in 69/72. Deck: [results/pieces/camera/feh/](../../../results/pieces/camera/feh/) (open with `feh -S name results/pieces/camera/feh/*.png`; overview first).

## Diagonal camera and earlier occlusion study
(The numbers below, including Kripner's 392 mm lens height, belong to the diagonal-camera study and the old fixed-overhead assumption. The overhead camera spec is ONLY what `overhead_pose.py` prints; for the long arm / 57 mm board that is lens height 664-691 mm, pole base about (230, -165) mm from the pan axis.)


Pipeline (all CPU; heavy steps go through `dibs`), run from the repo root with the chess-bot venv. Diagonal-camera study (final): `complement.py` -> `complement_analyze.py` -> `mount_check.py` -> `export_pose.py` -> `figs3.py` -> `deck2.py`; steps 1-6 below are the earlier occlusion study:

1. `positions.py results/pieces/camera/positions.json`  300 real positions (needs `data/pieces/pgn/games.pgn` from the chess-bot-pieces worktree).
2. `sweep.py --out DIR` elevation x azimuth sweep (add `--king 50|75`, `--dist-factors`); `BOARD_CELL=50 KING_MM=95` env for a 50 mm board.
3. `arm_sweep.py DIR OUT.json` arm metrics per placement (`ARM=stock|extended`; the extended URDF comes from branch `arm-choice`, set `ARM_EXT_URDF`).
4. `analyze.py DIR OUT.csv [arm.json]` table; `final_cams.py OUT.json [candidates.json]` exact candidate poses; `bsearch.py` option-B search.
5. `validate.py` (mask painter vs z-buffer), `validate_real.py` (real photos, run from the chess-bot-pieces root), `acc_curve.py` (measured accuracy vs elevation).
6. `figs.py`, `figs2.py`, `deck.py` build the feh deck in `results/pieces/camera/feh/`. `geom.py` holds the world frame (Kripner's) and assumptions.

## Parked arm and camera side (rest pose, issue #68)

Rule: **if a robot's natural fold is ever hidden by the overhead camera, put the camera on the side that keeps the fold clear.** The overhead camera stands behind and to the side of robot 0 (lens to its right), so a tall parked arm of that robot can hide the near ranks; the parking poses of `ik_chess/ik_chess/assets/imaging_poses.json` are searched against this camera pose (`overhead_pose()`), with 0 hidden board / border / piece-volume points as a hard constraint. Mirroring the lens offset to the other side of the robot is the lever if a fold is hidden; real robot-vs-robot play can add a second camera (the first rotated 180 deg about the board centre, behind the other robot; a point is then hidden only if both cameras lose it). As of 2026-11-18 both robots fold naturally with the standard single camera, once `Skills.go_home` can return along arcs (the folded arm's direct joint-space return sweeps the gripper through the board slab; the IK planner now also tries the reversed `leave_home` arcs). Details and numbers: [ik_chess/docs/REST_POSE.md](../../../ik_chess/docs/REST_POSE.md).

## Results & presentation

- Deck (committed, 19 slides, overview `00_overview_answer.png`): [results/pieces/camera/feh/](../../../results/pieces/camera/feh/); open it with `cd results/pieces/camera/feh && feh --caption-path captions --scale-down --auto-zoom -g 2300x1450 --sort name *.png`.
- Numbers: [RESULTS.md](../../../RESULTS.md), entries "Diagonal-camera pose" and "Overhead camera placement by simulation".
- Issue [#20](https://github.com/flhkl1/chess-bot/issues/20), PR #23 (merged).
- Related: [board geometry from two cameras](../../../docs/board_geometry.md) (calibrates the diagonal camera placed here), [wrist probe](../probe/README.md), [arm choice](../../robot/arms/README.md) (the arm this study assumes).
- All decks: [docs/PRESENTATIONS.md](../../../docs/PRESENTATIONS.md). Project index: [README](../../../README.md#subprojects).
