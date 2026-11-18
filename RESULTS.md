# Results log
One entry per experiment, newest first. Every number in the proposal must trace back to an entry here.

Template:
```
## YYYY-MM-DD: <experiment>
Code: src/... @ <commit or date> · Data: ... · Command: ...
Result: <table / numbers>
Notes: what broke, what's next
```

## 2026-11-17: Overhead camera placement by simulation (issue #20) - RESULTS
Code: src/pieces/camera/ (README there) · Data: results/pieces/camera/ (tables, candidates, positions) · Deck: results/pieces/camera/feh/ (open with `feh -S name`; captions/) · PR #23

**Answer.** (1) First choice, option C: keep the policy camera and ADD a perception-only camera, lens (x, y, z) = (-206, 32, 315) mm in the arm-base frame (+x = robot's right, +y away from the arm), aimed at the board centre, 45 deg down (a corner view from the arm side, h-file side). (2) If only one camera: option B, move the policy camera to (191, -55, 385) mm, optical axis 52 deg down (today 66), yaw 7 deg to the robot's left. (3) Option A (policy camera at the best view, (206, 32, 315)) gives the same vision as C1 with the largest policy mismatch. Bigger board (50 mm squares, 95 mm king): same angles, lens (-333, -20, 495) mm.

| camera | lens (x,y,z) mm | tilt / elev / az | <80% visible | <50% visible | head / base lost | read right, unseen sets [95% CI] | read right, seen styles | arm hides at READY / HOME | lens to arm volume stock / ext |
|---|---|---|---|---|---|---|---|---|---|
| current (Kripner) | 116, 31, 392 | 66 / 57 / 209 | 1.7% | 0.1% | 0.0 / 0.5% | 69% [58-81] | 98% | 0 / 31% | 87 / 84 mm |
| B small move (corner shift 91 px) | 191, -55, 385 | 52 / 46 / 213 | 8.3% | 0.2% | 0.0 / 4.1% | 86% [83-89] | 98% | 0 / 19% | 149 / 136 |
| A corner, arm side (shift 327 px) | 206, 32, 315 | 45 / 45 / 225 | 6.1% | 1.7% | 0.1 / 4.1% | 86% [83-89] | 98% | 0 / 2% | 83 / 82 |
| C1 2nd camera, arm-side corner | -206, 32, 315 | 45 / 45 / 135 | 6.3% | 1.3% | 0.1 / 3.6% | 86% [83-89] | 98% | 0 / 9% | 81 / 92 |
| C2 2nd camera, far corner | 206, 444, 315 | 45 / 45 / 315 | 5.5% | 1.2% | 0.2 / 3.6% | 86% [83-89] | 98% | 0 / 0% | 164 / 122 |

Elevation and azimuth are in the convention of the accuracy table (`pose()` of angle_stats.py: elevation of the lens seen from the board centre; azimuth 0 = behind White, 180 = arm side). **The current camera is 57 deg elevation, 29 deg off side-on (azimuth 209), not 66 deg: 66 deg is only the optical-axis tilt.** Checked by projecting the board corners through Kripner's camera and running `pose()`.

**Findings.**
- Occlusion falls steadily with elevation (pieces under 80% visible, averaged over 8 azimuths): 30 deg 24%, 40 deg 17%, 50 deg 10%, 60 deg 3.5%, 75 deg and up 0%. Corner views (azimuth 45/135/225/315) have 2.4x fewer overlapping pieces than side-on views at 45 deg (5.5-6% vs 13-14%); the advantage is gone below 35 deg. The sweep table is `sweep_main.csv` (122+ placements; `sweep_big50.csv` for 50 mm squares).
- Today's camera already has very little occlusion (1.7%). Lowering it raises occlusion; the reason to lower it is the MEASURED accuracy curve of the current model: unseen sets 86% at 40-45 deg, 84% at 50, 74% at 55, 65% at 60, 58-64% above (Fenit+ChessQ, bootstrap bands in `acc_curve.py`); seen styles are flat at 97-99% from 25 to 60 deg. Today's 57 deg sits on the steep part (69%, CI 58-81). That drop above 55 deg is a model/training-data effect (training photos are 20-60 deg), not geometry, and may shrink if the overhead-photo training run helps.
- If overhead photos do get added to training: converting simulated visibility into error with the video-frame calibration (below) gives 1.6-1.8% occlusion-driven error at ALL candidates above (B, A, C, current), i.e. no meaningful difference. So option B is neutral in that case, not harmful.
- Simulator vs reality (`validate_real.py`, camera position estimated from corners, king 1.7 squares): on 300 sampled held-out video frames (9,000 pieces) the error is 10.3% for pieces the simulator calls <50% visible, 4.4% at 50-80%, 1.9% at 80-95%, 1.4% at >=95%; with a hidden head (<50%) 14.6% vs 2.0%; within 35-50 deg, vis<0.8 gives 8.0% vs 1.5%. On Fenit (4,074 pieces, 21% error) there is NO relation (31% / 23% / 12% / 22% by the same bins): unseen-set errors are appearance errors, not occlusion. Fenit also shows corner views reading better than side-on ones within elevation bins (35-45 deg: 91% vs 64%, confounded by which sets were shot side-on), the same direction as the simulator.
- Renderer validation (`validate.py`): mean absolute difference 0.000-0.005 in per-piece visible fraction against an independent per-pixel z-buffer on three scenes, worst piece 0.05.
- Arm: with Kripner's SO-101 poses, at READY no square is hidden from any placement except the camera directly behind the arm (azimuth 180: lens inside the arm, 0-18 mm). The folded HOME pose hides 31% of the squares (the left files) from today's camera and 2-19% from the candidates: read the board at READY. Lens clearance to the arm working volume (sampled poses with the tip over the board, no IK): corners on the far side 160+ mm, arm-side corners 81-105 mm, side-on 40-56 mm, so side-on and straight-behind placements are rejected (60 mm rule). With the extended arm (+50 mm links, branch arm-choice, same joint angles) the READY pose reaches 446 mm high and B hides 2% of squares at READY; lens clearance to its working volume stays at least 82 mm for every candidate (A 82, C1 92, C2 122, B 136).
- King height sensitivity (all pieces scaled uniformly, 30.9 mm squares): at 45 deg a corner view has 3.0 / 5.5 / 22.9% of pieces under 80% visible for king 50 / 63 / 75 mm (`sweep_king_sens.csv`): if our set is fat the occlusion argument gets much stronger. 50 mm board with 95 mm king (ratio 1.9): corner 4.0-4.6%, side-on 8-10%.
- Standing back from the closest fit (1.25x, 1.5x the distance) slightly increases occlusion (e.g. corner 40 deg 13 -> 18%).
- Mount (see deck slide 11): the official 32x32 UVC mount is one fixed pose (Kripner's, lens 116 mm right, 31 forward, 392 up, 66 deg), the webcam mount has a hinge for tilt (height fixed, estimated 100-160 mm lower; unverified). Neither reaches the recommended lenses: C needs a clamp + pole + boom (or gooseneck); B needs a reprinted `cam_mount_top`. A mirrored official webcam mount at (-116, 31, 265..300) was tried and rejected (23-34 mm from the arm volume).

**Deviations from the design above.** (1) Base visibility counts only occlusion by other pieces on the lowest 18% of the piece (the footprint disk is hidden by the piece itself); head = top 35%. (2) Piece sizes are Kripner's measured heights and base radii (`pieces.json`) applied to the Poly Haven meshes. (3) Arm = Kripner URDF meshes at READY/AWAY/HOME ticks, working volume by random joint sampling (no IK), so clearance is conservative. (4) The accuracy combination is the two scenarios above rather than a fitted k. (5) Option B was searched under the 74.9 deg rectified image the policy sees (board corners 1% inside, piece tops may clip 3%, like Kripner's own view); with only the raw fisheye check the search wrongly chose higher cameras. (6) Elevation 15-90 deg x 8 azimuths with the closest-fit distance; distance and king-height variants on subsets.

**Assumptions and limits.** Our board, pieces and exact camera are unmeasured (issue #5): we assume Kripner's 30.9 mm squares and pieces, and an InnoMaker U20CAM with Kripner's calibration (rectified HFOV 74.9 deg, 1280x720; distortion only used for the in-frame check). Needed rectified HFOV: 77 deg at 16:9 for A/C (Kripner's own view needs the same); B needs the 74.9 deg view as built. Accuracy numbers are the 2026-11-17 curve of the multiset ViT-S with corners given; the unseen-set curve is confounded with azimuth and has wide bands above 55 deg (n=16-38 photos per 5 deg). The extended-arm model uses the same joint angles for READY/AWAY/HOME as the stock arm; the arm team will define their own. `swept_*.npz` plot inputs are gitignored (`*.npz`); regenerate with `save_swept.py`.

## 2026-11-17: Overhead camera placement by simulation (issue #20) - DESIGN (written before running)
Code: src/pieces/camera/ · Data: Poly Haven Staunton meshes (CC0), 300 positions from real games · Status: design only, no results yet

**Question.** Where should the overhead camera sit (elevation, azimuth, height, offset) so pieces hide each other least, while the whole board stays in view and the arm stays clear?

**World and assumptions (change them in `src/pieces/camera/geom.py`).**
- Frame = Kripner's (`third_party/vla-chess/chess/task.py`, `model.py`): arm base at the origin facing +y, z up from the table. Board centre (0, 238 mm), 30.9 mm squares, top surface 23.5 mm. Rank 8 is nearest the arm, file a is on +x.
- Reference camera: lens at (116, 31, 392) mm, looks at (116, 220, -34): optical-axis tilt 66.1 deg BUT, measured the way the accuracy curve bins photos (`pose()` of angle_stats.py: elevation of the lens as seen from the board centre), elevation 57.2 deg and azimuth 209 deg (the arm side is azimuth 180; the lens is 29 deg off side-on). So Kripner's camera sits in the 45-60 deg bin of the accuracy table, not 60-75 (checked by projecting the board corners through his camera and running pose()). Rectified pinhole HFOV 74.9 deg, 1280x720 (f = 835 px). We use the same pinhole for every placement; the lens distortion is ignored except for the field-of-view check.
- Pieces: Poly Haven Staunton meshes scaled to king 63 mm (Kripner's king), other heights by the ratios already in `blender_render.py` (P .52, N .70, B .78, R .58, Q .90 of the king). Lateral scale chosen so the king base is 0.67 of a square (Kripner's 20.6 mm). OUR set is not measured yet (issue #5), so we also sweep king height 50 / 63 / 75 mm.
- Arm: parked pose from Kripner's FK (`arm/so101_kin.py`, READY ticks), drawn as capsules between joint origins. Approximate; we only use it to say which squares and which camera positions are blocked.

**Placement grid.** Camera aims at the board centre. Elevation 15-90 deg in 5 deg steps (15-25 only to calibrate against real photos). Elevation and azimuth use the `pose()` convention of the accuracy table (elevation of the lens seen from the board centre; azimuth 0 = behind White, 180 = arm side = behind Black, 90/270 = beside the board; corners at 45/135/225/315; all 8 are swept because positions are not mirror symmetric). The camera aims at the board centre, so tilt equals elevation; we report both for the reference camera. Azimuth 0 is where the human player sits (blocked by hands/body): marked impractical. For every (elevation, azimuth) the distance along the viewing ray is the smallest one that keeps the board prism (8x8 squares, height of the king) inside the 1280x720 image with a 4 percent margin, using the real lens distortion for the check. That gives height and offset. Then a handful of fixed larger distances to show what extra standoff costs.

**Positions.** 300 positions from `data/pieces/pgn/games.pgn`, one random ply per game, stratified toward dense boards: 40 percent with 26+ pieces, 40 percent with 14-25, 20 percent with fewer. Fixed seed.

**Occlusion metrics (per piece, then pooled).**
1. Visible fraction = pixels of the piece's mask in the scene / pixels of its mask rendered alone. Masks are the exact projected triangle union at 640x360; pieces are depth-ordered by distance to the camera (pieces are disjoint, so this is exact for separate bodies). The flat board and the arm do not hide anything in the main run (arm handled separately).
2. Share of pieces with visible fraction < 50 percent and < 80 percent.
3. Head visibility: visible fraction of the top 35 percent of the piece (what tells a bishop from a pawn).
4. Base visibility: visible fraction of the footprint disk (what tells which square it is on). A piece is "lost" if base < 50 percent or head < 50 percent.
5. Pixels per square at the board centre and on the far row at full 1280x720.
6. Arm: share of squares hidden by the parked arm, from the same camera.
Validation: the mask method is checked against a brute-force per-pixel z-buffer (ray-triangle) on three scenes, and against real photos (per-photo errors vs predicted hidden share on ChessReD, Fenit).

**Combining with measured accuracy.** The measured curve (multiset ViT-S, 2026-11-17) already contains occlusion of the real photos, so we do not multiply the two. We report (A) accuracy read off the measured curve for the placement's elevation (current model, with its CI), and (B) a "retrained with overhead data" scenario: error = base error + k x (share of pieces lost), k fitted on the real photos from simulated occlusion vs error. Where A and B disagree, that gap is the part of the overhead penalty that is a training-data issue, not geometry.

**Decision rule.** Hard constraints first: whole board in view with margin; camera lens at least 60 mm from any arm point in the parked pose and outside the arm sweep volume; a mount that can be built (height 150-600 mm above table, camera within 400 mm of the arm base). Among the remaining, rank by expected piece-read accuracy under (A) with the lost-share as tie-breaker when A is within its CI; report the best at each azimuth family and compare three options: (A) move the policy camera to the best vision pose (policy input changes: re-collect demos / re-fine-tune), (B) policy-safe: best vision within a small change of Kripner's pose, (C) keep the policy camera and ADD a perception-only camera at the best vision pose (needs arm clearance, mount, whole board in view).


## 2026-11-17: BOARD GEOMETRY from two calibrated cameras (issue #35): DESIGN
Code: src/robot/board_geometry.py (module), board_geometry_sim.py + run_geometry_mc.py (Monte Carlo), board_geometry_render.py (MuJoCo renders + detector in the loop), tests/test_board_geometry.py. Output: board_model.json (schema agreed with the IK-player agent, #28).
**Goal.** From ONE snapshot of the overhead and the diagonal camera (+ their calibrations) give the 4 playing-area corners a1,h1,h8,a8 in the robot base frame (Kripner world frame: mm, arm base at the origin, +Y toward the board, table z = 0), square size, top-surface height, normal, yaw and per-corner uncertainty, for any board from 30.9 to 57 mm squares at any placement seen by both cameras.
**1. Intrinsics.** Each camera: ChArUco photos (src/robot/calib_charuco.py, 15-25 tilted views, cover the frame corners), K and distortion (k1, k2 enough; fisheye-like overhead k1 about -0.44).
**2. Extrinsics T_robot<-cam.** Lay the ChArUco board flat on the table in view of BOTH cameras, touch >= 4 of its inner corners with the gripper tip (arm FK -> robot frame), `rigid_fit` the board frame to the robot frame, then PnP of each camera against the ChArUco corners (`camera_pose_from_points`). Both cameras then share the same board->robot error (common mode) and it cancels in the joint fit up to the shared offset. Alternative for the overhead camera: the existing table-calibration touch points (table_calib.py) fed to the same PnP (z = 0 points, spread them past where the board goes). A homography-only table calibration (no PnP) is NOT enough for a raised board: a 15 mm slab seen 150 mm off-axis from 400 mm height shifts the corner by about 5 mm; the plane height has to be a fitted or known parameter.
**3. Corners.** 4 playing-area corners per view from the board finder + lattice refinement (BoardNet round 2); orientation (which is a1) resolved upstream per view; `resolve_corner_order` checks the cyclic labelling of the second view against the first by joint reprojection cost.
**4. Fit.** Unknowns p = (centre x, y, z, yaw, tilt x, tilt y, side S); S = 8 x square size. Residual = reprojection error (pixels, undistorted-normalised x focal) of the 4 corners in every view, weighted by the per-camera detector sigma; Levenberg-Marquardt. Two views: free x, y, z, yaw, S (16 observations, 5 unknowns; tilt optional). Covariance (J^T J)^-1 propagated to each corner = per-corner uncertainty (detector noise only; calibration error is measured in the Monte Carlo below).
**5. One view blocked.** Single-view fallback: z (and tilt) fixed to the calibrated plane / the board thickness (required input), free x, y, yaw, S (8 observations, 4 unknowns). Its accuracy is limited by the plane height error; the Monte Carlo reports 0 and +5 mm.
**6. Validation plan.** (a) Monte Carlo (numpy projection, thousands of boards): squares 30.9/45/50/57 mm, rig scaled with board size so both cameras see the board, detector noise 0.5/1/2 px, calibration error injected (extrinsic rotation/translation per axis, focal error), methods two-view / overhead-only / diagonal-only (plane height right and +5 mm). (b) MuJoCo renders of both cameras with pieces (osmesa), overhead rendered through its lens distortion, corners detected from the render two ways: naive hull-of-the-board-mask and an emulated lattice refinement (homography through the centroids of the fully visible squares), to see how piece occlusion hurts the corners.

### BOARD GEOMETRY RESULTS (2026-11-17; code above; numbers results/board_geometry/{mc_rows,render_rows,summary}.json; deck results/board_geometry/feh/)
Setup: overhead like Kripner's (lens (116,31,392), HFOV 74.9, k1 -0.44, 1280x720), diagonal at 45 deg elevation, 80 deg HFOV, from the (+x,-y) corner direction; both scaled up by size/30.9 for bigger boards so both see all corners; boards at random pose (+-60 x +-40 mm, +-25 deg yaw), 15 mm slab. Calibration error = shared touch error of the board->robot fit (applied to both cameras) + independent per-camera PnP/intrinsics error (levels in the table). Single-view z prior = thickness measured +- 1 mm.
**Monte Carlo** (150 boards x 4 sizes per cell, 1 px corner noise; median / p90 corner error, mm; sq = median |square size error|):
| calibration | method | corner med / p90 | sq mm | yaw deg (med) |
|---|---|---|---|---|
| ideal | two views free z | 1.08 / 2.1 | 0.06 | 0.05 |
| ideal | two views + z prior 2 mm | 1.02 / 1.9 | 0.06 | 0.05 |
| ideal | overhead only | 1.22 / 2.3 | 0.08 | 0.06 |
| ideal | diagonal only | 1.74 / 3.0 | 0.10 | 0.10 |
| ideal | overhead only, z 5 mm wrong | 5.88 / 6.3 | 0.41 | 0.06 |
| good (touch 0.2 deg 1 mm; cam 0.05 deg 0.5 mm 0.2% f) | two views z prior / overhead only / diagonal only | 2.6 / 2.3 / 2.9 | 0.11 / 0.13 / 0.14 | 0.16 / 0.16 / 0.18 |
| typical (touch 0.35 deg 1.5 mm; cam 0.15 deg 1.5 mm 0.5% f) | two views free z / z prior / overhead / diagonal | 5.9 / 5.4 / 4.4 / 5.3 (p90 11.4 / 9.3 / 6.8 / 9.6) | 0.26 / 0.23 / 0.22 / 0.24 | 0.27 / 0.26 / 0.27 / 0.29 |
| poor (touch 0.6 deg 3 mm; cam 0.3 deg 3 mm 1% f) | same four | 11.7 / 10.6 / 7.9 / 9.8 | 0.5 / 0.46 / 0.45 / 0.45 | 0.46 |
**Detector in the loop** (MuJoCo, 160 boards, 24 random pieces, ideal extrinsics, overhead through its distortion): corners from an emulated lattice refinement (homography through the centroids of the fully visible squares, ideal segmentation): median 0.49 mm (p90 0.75) two-view, 0.54 overhead only, 0.49 diagonal only; square size 0.04 mm, yaw 0.01 deg. Naive hull of the visible board pixels (pieces hide edge squares): 3.3 mm median, p90 10.6 mm. So the corner detector (occlusion handling) matters more than the number of views. The lattice emulation uses perfect segmentation: real detectors will be worse; sensitivity is the 0.5/1/2 px noise sweep (slide 04).
**Findings.** (1) Once the extrinsics are imperfect, two views do NOT beat the better single view at known plane height (typical: 5.4 vs 4.4 mm): the joint fit has to compromise between inconsistent cameras, and a free z amplifies it. A soft z prior (measured thickness +- 2 mm) recovers most of the loss. (2) Two views win when the plane height is unknown or wrong (a 5 mm error costs a single view 5.9 mm; the two-view fit finds z to 0.6 mm when calibration is good), when one camera is blocked (fallback), and as a check: the per-view reprojection rms flags a bad calibration. (3) Accuracy floor = extrinsic calibration: 'good' calibration gives 2.3-2.9 mm, 'typical' 4-6 mm, which is borderline for a 30.9 mm square (grasp tolerance ~5 mm) and fine for 45-57 mm squares. Therefore the real procedure needs the touch verification, ideally a 2-corner touch refinement of the board model (not built yet). (4) Square size comes out within 0.1-0.25 mm and yaw within 0.3 deg (typical), so the rotation of the board is much better known than its position. (5) The fit's predicted sigma (detector noise only, 0.8-1.4 mm) under-reports the real error under calibration error (4-6 mm): do not read it as the total error.
Not done: real photos (no diagonal-camera data yet, questions sent to the user), a touch-based refinement, the wrist-camera local refinement, tilted-board two-view fit (implemented via fit_tilt, not evaluated).

## 2026-11-17: WRIST PROBE (issue #21): per-square uncertainty + a second look with the arm's wrist camera: DESIGN (written before scoring)
Code: src/pieces/probe/ (extract.py = run the overhead model once and store raw outputs; the rest is numpy on that file). Model: the multiset ViT-S, upright crops (results/pieces/multiset/cls/vits_upright), corners = ground truth, orientation known. No retraining.
**Goal.** For every square a calibrated 13-class posterior (empty, PNBRQK, pnbrqk); an uncertainty per square (entropy, top-2 margin, most likely alternative); a policy that picks N squares per turn for the wrist camera to look at; a fusion rule that merges the wrist reading into the overhead posterior. Independent of where the overhead camera is: it only consumes the model's per-square outputs.
**1. Uncertainty model.** 13-class posterior as in rules/move_reader.py: [P(empty), P(type) P(white), P(type) P(black)], P(type) = softmax(type logits / T), P(white) = sigmoid(a (lum - b)). Calibrated by minimising the 13-class NLL of (T, a, b) on validation (vid_val 115 frames + ChessReD val 330). Variants compared on the same held-out sets: raw (T = 1, a = 4), val-only T, and a REGIME-AWARE recalibration, because the validation sets are ~99% accurate and the robot camera (~66 deg) is the weak regime: (i) temperature per elevation bin (< 45, 45-60, > 60 deg; the elevation comes from the corners / the camera pose, so it is known on the robot), (ii) a confusion-style recalibration P(true | predicted type, elevation bin) with Dirichlet smoothing toward the model posterior. (i) and (ii) are fitted on Fenit with GROUPED cross-validation (photos grouped into game sequences = connected components of photos whose labels differ in <= 12 squares), and evaluated on the held-out folds. I check early whether the overhead model is CONFIDENTLY wrong on the king (the 6% K on Kripner): if the errors have high confidence, no entropy policy will pick those squares and a regime-aware prior is the only fix.
Metrics: ECE (15 equal-mass bins) of the top-1 probability, computed on occupied squares and on all squares (empties are 65% of squares and flatter the pooled ECE), NLL, Brier; reliability diagrams per set and per elevation bin; selective accuracy / risk-coverage on occupied squares (error rate among the squares kept when the k most uncertain are removed), 'share of all piece-type errors in the k most-uncertain squares of a board' for k = 1, 2, 4, 8 (the probe budget) for entropy, margin and 1 - p_max; AUROC of uncertainty for error.
**2. Wrist-look model.** A wrist look at square s is modelled as a second, closer, oblique (target seen at ~30-60 deg from ~15-25 cm) reading by the same network family. Its accuracy is estimated from real photos at 30-60 deg: the confusion matrix C[true, predicted] (13x13, Dirichlet-smoothed) and the calibrated posterior of the wrist look. Two bounds: PESSIMISTIC = Fenit 30-60 deg photos (new board and set, the overhead model's own weak set), OPTIMISTIC = ChessReD / video 30-60 deg (in-distribution). The true close-range wrist camera is unmeasured (see 5b).
**3. Probe policy** (budget N per turn, N in 0, 1, 2, 4, 8). Baselines: random squares among the occupied ones; top-N by entropy; top-N by 1 - p_max; EXPECTED ERROR REDUCTION: gain(s) = sum_j max_c p_s(c) C[c, j] - max_c p_s(c) (the expected accuracy of the square after one wrist look minus now), top-N by gain, optionally with a viewpoint cost; ORACLE = probe exactly the wrong squares (upper bound). Neighbour coverage: a wrist view covers the target plus its neighbours, so a plan may take one view for two uncertain adjacent squares (greedy set cover, option `coverage`). Viewpoint: geometric approximation (the sim has no usable wrist-camera FK/IK in the repo, to be checked in the code): camera on a circle around the target square, standoff chosen so the target is seen at 45 deg elevation (30-60 allowed), azimuth chosen among 8 candidates to avoid tall occupied neighbours (clear line of sight = fewest tall pieces within the sight cone) and to lie within the SO-101 reach radius around the base.
**4. Fusion.** Posterior after the look: p proportional to p_o^alpha p_w^beta / pi^(alpha + beta - 1) (tempered Bayesian product; pi = class frequency; alpha = beta = 1 is the naive Bayes product, alpha + beta < 2 hedges the correlated errors of two looks at the same physical piece). alpha, beta are fitted by NLL on one half of the pair data and evaluated on the other (grouped by game), alpha = beta = 1 and the wrist-only posterior reported next to it. Optional: legal-move constraints as a prior (src/pieces/rules).
**5. Evaluation, on real images, with an honest protocol.**
(a) PAIRS. No real position is photographed from several angles at the same instant: ChessReD has exactly one photo per (game, move) and Fenit has 297 distinct label vectors in 299 photos. BUT both are game sequences (ChessReD val/test: 6 games x ~100-120 consecutive moves, one phone per game, elevation 19-67 deg, sd 7-8 within a game, consecutive photos 5-8 deg apart; Fenit: 181 of 299 photos have another photo with <= 6 squares different, median elevation gap 6.6 deg, elevation range 20-91). So the multi-view unit is a SQUARE-LEVEL PAIR: two photos A, B of the same game whose labels differ on <= 8 squares (<= a few plies), looked at only on the SHARED squares (the 64 - changed squares with the same label in both photos), which in reality hold the same piece. First look = the steeper photo A (the 'overhead'), probe = the flatter photo B (elevation lower by >= 10 deg, B in 30-60 deg when available). Fusion at a shared square is then fully real (different camera pose, the same physical piece, same set). Metrics on the shared squares of A: piece-type errors and 'board right' (all shared squares right) versus probes (0, 1, 2, 4, 8), the share of residual errors left, versus random probing and the oracle. Limits: ChessReD is ~99.8% accurate so the headroom there is tiny (stated, reported anyway); Fenit steep photos have the headroom; consecutive photos of a game are not independent (bootstrap over games / sequences, not over photos); pairs are only 5-30 deg apart, which is MUCH less different than overhead-vs-wrist, so error correlation of the two looks is OVERestimated (conservative for fusion gain).
(b) CLASS-POOL SIMULATION (board-level, many probes): first look = every photo of an elevation bin, probe = the stored reading of a random square of the SAME true class from a pool of 30-60 deg photos of the same set (excluding the photo itself): this reproduces wrist accuracy with independent errors; reported as the optimistic bound for errors beyond what (a) can show.
(c) KRIPNER wrist frames (the real robot, king): timeboxed. A close wrist view does not show the 4 board corners, so the pipeline's rectification does not apply; route = hand-mark the target square's corners (or a local lattice) on ~50 approach-stage frames, warp into the canvas, classify with the multiset model and with the ChessReD-only plain-crop ViT-S (T2). If not feasible it is reported as a feasibility finding, not a result.
**Deliverable API** (src/pieces/probe/): posteriors(raw, calib) -> (64, 13) calibrated; uncertainty(post) -> dict(entropy, margin, alt, ...); plan_probes(post, budget, confusion, ...) -> squares (+ viewpoints); fuse(post_overhead, post_wrist, alpha, beta, prior). Deck in results/pieces/probe/feh/.

### WRIST PROBE RESULTS (2026-11-17; design above; code src/pieces/probe/*, numbers results/pieces/probe/*.json, deck results/pieces/probe/feh/, tests tests/test_probe.py)
Deviations from the design: (1) colour: the luminance logistic alone gave 285 colour errors on Fenit occupied squares, so P(white) uses the deployed rule (2-means of the colour embeddings of the occupied squares, white = higher mean luminance, logistic slope k fitted by NLL; luminance logistic only as fallback for one-sided boards), then T is fitted with colour fixed; (2) the confusion-style recalibration is reported but was not better than the per-elevation temperature; (3) (c) the Kripner wrist-frame test was NOT done (see below); (4) ChessQ was not included (orientation of the verified corners not stored with them). Overhead camera elevation: the robot's view is ~57 deg at the board centre (camera-placement agent #20), i.e. the 45-60 bin; Fenit 45-65 is the proxy.
**1. Calibration (13-class posterior; fitted T = 0.68, colour slope k = 4.3 on vid_val 115 + ChessReD val 330; Fenit per-elevation T = 1.03 / 1.17 / 1.41 for < 45 / 45-60 / >= 60 deg, grouped 5-fold CV over 34 game sequences).** ECE of the top-1 probability on OCCUPIED squares (accuracy in brackets):
| set | raw | val-fitted T | regime T (fitted on Fenit; CV for Fenit) |
|---|---|---|---|
| video test, 1906 boards (97.8%) | 0.173 | **0.013** | 0.016 |
| ChessReD test, 306 (99.2%) | 0.188 | **0.003** | 0.033 |
| Fenit, 299 (78.9%) | 0.090 | 0.151 (mean confidence 0.94) | **0.072** |
Raw is UNDER-confident in distribution (T < 1 sharpens), val-fitted T is OVER-confident on a new set: calibration does not transfer, so it must be fitted on the robot's camera (a few labelled frames; Kripner's lone-king frames are an example). Reliability per set and per elevation bin in calib.json (elev_bin keys), slides 01-02.
**2. Uncertainty predicts errors.** Share of a board's wrong squares inside its k most uncertain squares (1 - p_max), k = 1 / 2 / 4 / 8: Fenit (regime T, CV) 16 / 28 / 45 / 63% (random 2 / 3 / 6 / 10%); video test 39 / 60 / 79 / 92%; ChessReD test 38 / 57 / 70 / 79%. Entropy and margin rank like 1 - p_max (calib.json). Risk-coverage, occupied squares, error at coverage 50 / 70 / 90 / 100%: Fenit 3.5 / 8.4 / 16 / 21%, video 0.1 / 0.1 / 0.3 / 2.2%, ChessReD 0 / 0 / 0.1 / 0.8%. AUROC of 1 - p_max for the error event (occupied): Fenit 0.85, video 0.95, ChessReD 0.97.
**3. Kripner's real overhead king (363 a-f frames, consensus grid; the model calls it K 5.8%).** Mean confidence of the call 0.55 (raw), so the error is NOT confident under the raw posterior; the king's square is among the 4 most uncertain squares of the board in 88% (raw) / 73% (val-T) / 70% (Fenit regime T) of frames, top 8: 98 / 86 / 87%. With val-fitted T, 57% of the wrong king calls have confidence > 0.8 (it would hide them). So an uncertainty-driven probe policy picks the king's square. (kripner_overhead_uncertainty.json)
**4. Probes on REAL square-level pairs** (first look = the steeper photo (elev >= 45), probe = a photo of the same game / sequence at >= 8 deg lower elevation whose labels differ on <= 8 squares; each first look used once with its closest partner; evaluation on the shared squares; planner sees only the first look's posterior and a wrist confusion matrix from other games / folds; (alpha, beta) fitted on the other folds; bootstrap groups = games / sequences; pairs_eval_same.json, pairs_eval_t2.json). Wrong squares per board (boards with all shared squares right in brackets) versus probes N:
| set (pairs; first look median elev; median gap) | policy | 0 | 1 | 2 | 4 | 8 | all shared |
|---|---|---|---|---|---|---|---|
| ChessReD val+test (369; 54 deg; 14 deg) | random | 0.13 (89%) | 0.12 | 0.11 | 0.10 | 0.08 | 0.02 (98%) |
| | entropy | | 0.07 (95%) | 0.04 (96%) | 0.03 (97%) | 0.03 (98%) | |
| | expected error reduction | | 0.07 (94%) | 0.05 (96%) | 0.04 (97%) | 0.03 (98%) | |
| | oracle | | 0.03 (98%) | 0.02 | 0.02 | 0.02 | |
| Fenit (78; 55 deg; 23 deg), same reader | random | 2.72 (38%) | 2.59 | 2.59 | 2.51 | 2.46 | 1.86 (47%) |
| | entropy | | 2.47 (45%) | 2.36 | 2.19 | 2.09 | |
| | expected error reduction | | 2.50 (45%) | 2.37 | 2.19 | 2.06 | |
| | oracle | | 2.50 | 2.37 | 2.27 | 1.99 | |
| Fenit, probe photo read by the ChessReD-only plain-crop ViT-S (T2) | expected error reduction | 2.72 (38%) | 2.47 (49%) | 2.42 | 2.26 | 1.97 | 1.41 (49%) |
Fusion: fitted (alpha, beta) = (0.8-1.0, 0.6-0.8) on ChessReD, (0.4-0.6, 0.4-0.6) on Fenit; alpha = beta = 1 is as good as tempered on ChessReD up to 8 probes and worse on Fenit (2.27 vs 2.06 at 8 probes, 2.09 vs 1.86 all shared): where errors are systematic the two looks are not independent and the tempered product (total exponent ~ 1) is the safer rule. Wrist-only (replace by the probe photo): ChessReD 0.25, Fenit 2.50 wrong per board (the probe photo alone is not better than the first look: fusion is the gain). Selection: expected error reduction ~ entropy ~ 1 - p_max (no significant difference at these sizes; the confusion-aware gain would matter when the wrist accuracy depends on class); all three beat random clearly on ChessReD (4 probes: 0.03-0.04 vs 0.10), and the oracle shows the ceiling (probe-all = 0.02 on ChessReD: the remaining errors are ones the probe reads wrong too).
**5. Class-pool simulation** (65 Fenit first looks >= 50 deg, 3% fully right; each probe = a real calibrated reading of a random same-class square from 30-60 deg photos, independent errors; sim_pool.json; tempered (0.6, 0.6)): wrong squares per board (boards right) after N = 0 / 4 / 8 / 16 probes, EER policy: in-distribution wrist accuracy 4.45 (3%) / 2.4 (42%) / 1.5 (57%) / 0.54 (65%), random 4.45 / 3.0 / 2.2 / 1.0, oracle 4.45 / 1.7 / 0.55 / 0.15 (85%); Fenit-quality wrist accuracy 4.45 / 2.7 / 2.3 / 1.5 (random 3.4 / 2.7 / 2.2). One run of 65 boards, so boards-right percentages are +-6 points (non-monotone entries are noise).
**6. Viewpoints.** viewpoint.py (geometric, board-frame mm, 4x4 camera-to-board pose): 45 deg elevation (30-60 allowed), 180 mm stand-off, 8 azimuths, clear line of sight to the target's mid-height past taller neighbours (cylinder model), inside an assumed reach ring around the base, nearest the base side; unit-tested (clear of a king on the near side). It is an approximation: no FK/IK, no joint limits, base position and piece heights are parameters. The IK agent's `src/robot/wrist_cam.py` (K, camera_pose(joint_state), project, crop_square) will give the real pose; the probe needs only that pose and the crop.
**7. Kripner wrist frames (5b): attempted, NOT scored (FK pose too inaccurate).** I downloaded wrist file-000 (49 episodes, 200 MB, deleted afterwards) and extracted 196 frames at the pick / carry stage marks. At pick + 0.3-0.6 s the king is large (about 100-150 px across at 1280 px) and the board lattice (3-5 squares) is visible, but the gripper jaws are in view and not the whole board, so BoardNet + refinement cannot give corners. (a) Direct SIFT + RANSAC homography from the wrist frame to the overhead-rectified canvas failed (0-58 inliers, degenerate warps). (b) With the shared module (src/robot/wrist_cam.py, PR #30) and the joint state of each frame (observation.state through arm.mapping.urdf_from_deg; board centre (0, 238) mm, yaw 180 from the overhead image orientation: a1 at +x, +y), the lattice projected onto the undistorted wrist frame lands on the board but is rotated ~10-15 deg, shifted by about a square or more and mis-scaled (slide 09): the pose carries Kripner's rig-fit, joint-offset and board-position errors, there is no hand-eye calibration of our own. (c) A grid search of the board offset (+-60 mm) and yaw (+-30 deg) maximising the checker-pattern correlation (wrist_king.py fit_pose) reaches correlations 0.7-0.98 but the fitted lattice still does not sit on the squares, since camera height and pitch errors are not in the 3 searched parameters. So the rectified-canvas king test was not run; it needs a full 6-DoF camera fit to a detected lattice (PnP from the visible corners) or a hand-eye calibration. For the IK agent: projecting by FK alone is not accurate to better than ~1 square on these real frames.
**Honest gap between these proxies and our robot.** (1) The pairs are 5-30 deg apart from a smartphone at 30-60 deg and 1-2 m, not a 15-25 cm wrist camera: less different than overhead vs wrist, so error correlation is overestimated (conservative for fusion), but the wrist look's higher resolution and viewpoint choice are not measured. (2) Squares that are probed are 'unchanged' squares of nearby plies; the changed squares are excluded. (3) ChessReD is at ceiling (headroom 0.13 squares/board), Fenit is one board and one piece set (78 pairs, 4-5 independent sequences per fold): its errors are systematic (pawn -> bishop 95, king -> bishop 67 of 3.9k occupied squares), which is what limits a same-reader probe. (4) Calibration shifts with the set: val-fit T is wrong on Fenit; the robot camera needs its own calibration. (5) The class-pool simulation assumes independent errors. (6) Colour posterior uses the board-level 2-means rule (needs both sides on the board; fallback luminance).
Reading: uncertainty is a usable error detector (the 4 most uncertain squares hold 45-79% of a board's errors), the king on the robot overhead is flagged, uncertainty-chosen probes beat random clearly, and fusing a second real look removes most remaining errors where the probe reader is independent and accurate (ChessReD 89% -> 97% boards right with 4 probes); where the same reader repeats systematic confusions (Fenit) the gain is small (2.7 -> 2.1 wrong squares) and a different reader or a really different view (the close wrist camera) is what has to supply the independence.

## 2026-11-17: Arm choice for the chess robot: Extended SO-101 vs 6-DoF elbow-roll SO-101 (issue #31; design first, then the numbers)
Code: `src/robot/arms/` (README there) · Data: STLs of rabhishek100/so101-6dof-and-extended-versions (Apache-2.0), official SO-101 MJCF/URDF · Deck: `results/arm_choice/feh/` · PR #34
**Design.** Question: which modified SO-101 reaches a medium-to-tournament chess board robustly? The user guessed the elbow (6-DoF) arm reaches further. Steps: (1) board sizes from FIDE/USCF/retail: target 45 mm ("medium") to 57 mm (USCF/FIDE standard) squares, king = 1.67 x square (75-95 mm); (2) measure link lengths from the STLs, never from the README; (3) planar reach model of each arm from its URDF (FK checked against MuJoCo); (4) "workable board" = on all 64 squares grasp a pawn AND a king, carry a pawn over the king + 15 mm, reach a tray and the clock (two board sides), for a stated tilt allowance of the gripper from vertical, over all base placements (behind/side/corner, distance); (5) accuracy (encoder 0.088 deg, backlash +-0.5 deg), torque (STS3215 stall 19.5 kg.cm at 7.4 V, 30 at 12 V, 1/345), software, pi0.5, build cost; (6) a recommendation. Pre-stated limits: the model is planar and static, ignores collisions between the hand and neighbouring pieces, and the Amazon set B07LF51GRC could not be fetched (503/403) so its size is open (issue #5).
**Measured link lengths (mm, shoulder-elbow / elbow-wrist).** Stock 116.0 / 135.0. Extended 165.0 / 184.6 (plates +50.0 / +50.2). 6-DoF 116.0 / 134.4: the elbow-roll servo sits inside the forearm, the upper-arm plate is the stock plate. So the 6-DoF arm does NOT reach further; the extended arm does (+99 mm of total link length).
**Largest fully workable square size (mm, best base placement; "none" = no size >= 30 mm works):**
| tilt allowance | stock | extended | 6-DoF | extended + 6-DoF (hypothetical) |
|---|---|---|---|---|
| <= 2 deg (vertical) | none | 34 | none | 34 |
| <= 15 deg | none | 40 | none | 40 |
| <= 30 deg | none | 42 | none | 42 |
| <= 40 deg | 31 | 46 | 31 | 46 |
| <= 50 deg | 35 | 50 | 35 | 50 |
| <= 60 deg | 38 | 52 | 38 | 52 |
Reading: the stock arm needs ~40 deg of tilt even for Kripner's 30.9 mm board (consistent with his demos) and cannot grasp vertically on all squares at any size >= 30 mm. The extended arm does 40 mm squares at <= 15 deg and 45-46 mm at <= 40 deg; 51 mm only at ~60 deg; 57 mm (USCF/FIDE standard) is not workable for any variant even at 70 deg (limit 55 mm), because the far corner is out of reach. Best placement: centred on a board side (behind White or on either side, symmetric), pan axis 60-75 mm from the playing area; corners are far worse (45 mm board not workable). Grasp-only (no carry/tray/clock) limits are 1-4 mm larger (reach.json).
**Trade-offs.** TCP error (encoder + backlash, worst case): 9.5 mm at r=300 for both arms, 12.2 mm (6.3 RMS) at r=420 for the extended; encoder alone < 1 mm. Torque with a 60 g king: extended shoulder 1.24 N.m at r=420 (65% of 7.4 V stall, 42% of 12 V); stock 1.0 N.m at its limit r=380; use 12 V servos on shoulder and elbow. Links bend < 0.1 mm; servo compliance dominates. Software: none for extended; plugin + 7th joint for 6-DoF. pi0.5 (stock-arm checkpoint): re-fine-tune on new-arm demos. Wrist camera mount: compatible (on the gripper). Build: print 2 plates (+2 for the leader), longer cables.
**Recommendation.** Build the Extended SO-101; buy or print a 45 mm-square board (king ~75 mm) with the base centred behind White, pan axis ~70 mm from the board edge; 40 mm squares give near-vertical grasps; do not use 57 mm tournament squares (and 51 mm needs a risky ~60 deg tilt). Print the two extended plates (follower, ideally leader too), order longer servo cables and 12 V STS3215 1/345 servos for shoulder_lift and elbow_flex. Measure the Amazon set and read the answer off `04-03_min_tilt`. Not done: collision checking of the hand among neighbouring pieces, real-arm sag and backlash measurements, the 6-DoF roll axis position (approximate).

## 2026-11-14: Phase 2 R1-full and R1-equal (homography views of the bulk-set photos / trajectories) (designs: entries below)
Commands: `run_r1.sh full`, `run_r1eq.sh lao_elev|lao_az|full`. R1-full: +2,880 views (2.0 per photo); R1eq: views at the SAME 240 source photos / trajectories as the ViewCrafter bulk set (frames k=3..24 step 3), kept 1,116 (LAO-elev), 302 (LAO-az), 1,902 (full) after the 0.5-square check. Cells: per-square % / all-64 % with GT corners / all-64 % with detected corners (95% CIs), reference = the model without views.

| Arm, test subset | reference (no views) | with views |
|---|---|---|
| R1-full, all test (n=306) | 99.8 (99.7-99.9) / 90.5 (86.9-93.5) / 92.5 (89.5-95.1) | 99.8 (99.7-99.9) / 92.8 (89.9-95.4) / 92.8 (89.9-95.4) |
| R1-full, elev >= 45 (n=67) | 99.8 (99.6-99.9) / 88.1 (80.6-95.5) / 92.5 (86.5-98.5) | 99.9 (99.7-100.0) / 91.0 (83.6-97.0) / 89.6 (80.6-95.6) |
| R1-full, Black half (n=149) | 99.9 (99.8-99.9) / 92.6 (87.9-96.6) / 94.0 (89.9-97.3) | 99.9 (99.8-100.0) / 94.0 (89.9-98.0) / 93.3 (88.6-97.3) |
| R1eq-LAO-elev, elev >= 45 (reference: LAO-elev) | 99.0 (98.4-99.4) / 70.1 (58.2-80.6) / 71.6 (59.7-80.6) | 99.2 (98.7-99.6) / 76.1 (65.7-85.1) / 70.1 (59.7-80.6) |
| R1eq-LAO-elev, elev >= 48 (reference: LAO-elev) | 98.4 (97.7-99.1) / 56.4 (41.0-71.8) / 59.0 (43.6-74.4) | 98.7 (97.9-99.4) / 61.5 (46.2-74.4) / 56.4 (41.0-71.8) |
| R1eq-LAO-az, Black half (reference: LAO-az) | 99.1 (98.8-99.3) / 68.5 (61.1-75.8) / 69.8 (61.7-77.2) | 99.0 (98.7-99.3) / 66.4 (58.4-74.5) / 73.8 (66.4-80.5) |
| R1eq-full, all test (reference: BASE) | 99.8 (99.7-99.9) / 90.5 (86.9-93.5) / 92.5 (89.5-95.1) | 99.7 (99.6-99.8) / 87.3 (83.7-90.8) / 90.8 (87.6-93.8) |

Reading: on the full-data model, homography views give a small gain on the steep photos (>= 45 deg: 88.1% -> 91.0% of boards) and overall (90.5% -> 92.8%), all within overlapping CIs; the equal-source variant R1eq-full gives no gain (87.3% overall). For the held-out angles the equal-source homography views help LAO-elev (>= 45 deg: 70.1% -> 76.1%; >= 48 deg: 56.4% -> 61.5%, a smaller gain than R1's 80.6% / 69.2% with 2.1k views from 1,182 photos, i.e. more views and more source photos help) but not LAO-az (Black half 68.5% -> 66.4% with only 302 views limited to the 40 source photos). One seed each; gaps of this size are inside the CIs.

## 2026-11-15: STRESS T5 Fenit (DESIGN, written before scoring)
Data: Fenit (Harjanto, Oei, Susanto, Binus University; Mendeley Data wpp9xnbcp6, CC BY 4.0, 983 files: 151 photos with the FEN in the file name + 340 photos with a timestamp name and no FEN + 491 label files). Only the 151 FEN-named photos can be scored (the others have box labels but no position and no orientation). Fetched with a generic User-Agent, each photo (7-10 MB) downscaled to <= 1600 px long side and stored locally (never committed, not redistributed). Label format (verified on overlays): YOLO-pose txt, class 0 = Board with 4 corner keypoints, classes 1-12 = pieces (names in data.yaml) with box + 4 keypoints. Ground truth per photo: the 64 labels = the FEN in the file name; board orientation is recovered from the pieces: the board keypoints are re-ordered as a1,h1,h8,a8 (unmirrored winding), each of the 4 rotations is tried, every piece box's base point (box centre + 0.38 x height) is assigned to a square through the homography, and the rotation with most agreement with the FEN is taken. Consistency check (automatic): a photo is KEPT only if 100% of its labelled pieces land on the squares the FEN says, the number of boxes equals the number of FEN pieces, and the FEN has >= 3 pieces (dropped photos with reasons are in gt.json, written by fenit_build.py). Overlay sheets (grid + piece letters, green = agrees with FEN) were viewed before scoring. Corners = the dataset's board keypoints (a Fenit annotator's corners, so ground-truth-corner scoring, as ChessReD). Camera elevation per photo from the corners with the angle estimator (focal length from the board's vanishing geometry, fallback f = longest image side), bins 0-45 / 45-65 / 65-91 deg. Models scored: BASE (ChessReD only, real-trained SquareNet) and the best T2 model. Metrics per bin: squares %, exact boards, occupancy (empty vs piece), colour (white vs black among squares occupied in both), type (among colour-correct), bootstrap CI over photos. Command: src/pieces/real/stress/fenit_score.py.

## 2026-11-15: STRESS T3 crop shape by camera angle (DESIGN, written before the runs)
Question: which per-square crop works best at which camera elevation? Same backbone (ImageNet ResNet-18, fine-tuned), same data (ChessReD2K train, 1,442 photos), same epochs (15), batch (4 boards), seed (1), head and losses; only the crop differs (crop_models.CropNet): (a) `r18-tight`: the square plus 0.1 margin (1.2 x 1.2 squares) resized to 140x140; (b) `r18-current` ("headroom": square + 2.4 squares up + 0.9 each side, 2.8 x 3.7 squares, 182x140), trained once in T2 and reused here; (c) `r18-upright`: the same box rotated per square so that its long axis follows the projected vertical. Geometry for (c): board homography from the 4 corners + focal length (the dataset's estimated f) gives the camera centre; the point on the board under the camera (nadir) is mapped into the canvas, and a tall piece leans along the ray nadir -> base in the rectified canvas, so the crop for each square is rotated to that direction (pose.py; checked visually, tall pieces stand upright in the crops). Canvas, jitter and augmentation unchanged. Score: ChessReD2K test (306 photos), ground-truth corners, squares % and exact boards per elevation bin (15-30, 30-40, 40-50, 50-80 deg; bins as in the angle estimator), 95% bootstrap CI over photos; Fenit overhead (65-90 deg, T5) for tight vs headroom if the Fenit data is ready. Upright needs a focal length: for ChessReD it is the estimate, for Fenit an assumed f = image width (stated there). One seed per arm, so differences below about 0.3 points are noise.

## 2026-11-15: STRESS T2 backbone: ImageNet ResNet-18 vs pretrained DINOv2 ViT-S on the SAME crops and training data (DESIGN, written before the runs)
Question: does a pretrained ViT generalise better (to unseen angles and to unseen sets) than the ImageNet ResNet-18 when both classify the same per-square crops? Models (src/pieces/real/stress/crop_models.py): every square is cut from the rectified board canvas by roi_align (the current crop: square + 2.4 squares up + 0.9 each side, 2.8 x 3.7 squares, resized to 182x140) and classified by (a) `r18-current`: torchvision ResNet-18 (ImageNet weights, fine-tuned); (b) `dinos-frozen-current`: DINOv2 ViT-S/14 (HF `facebook/dinov2-small`, Apache-2.0, ungated; frozen, CLS + mean-patch features, trained MLP head only); (c) `dinos-ft-current`: same ViT-S fine-tuned (backbone lr 0.05x the head). Heads/losses identical to SquareNet (type, side embedding, luminance), same canvas, augmentation and corner jitter. ViT-B/14 was NOT run (disk and time). Training data: ChessReD2K TRAIN only (1,442 photos; LAO variants: elevation < 45 deg and White half), model selection on real validation photos with the same filter. Epochs: r18 20, ViT frozen 15, ViT fine-tuned 8 (batch 2 boards = 128 crops for the ViT because of the 8 GB GPU), lr 1e-3 (head). Score: (1) ChessReD test with ground-truth corners; (2) the LAO-elev and LAO-az held-out tests for the fine-tuned ViT and the ResNet (LAO-trained versions, trained on the allowed angles only); (3) ChessQ on the verified-corner photos (T1 protocol, automatic orientation rule). Also reported: the existing whole-board `SquareNet` (ROI-align on a ResNet-18 feature map) as a reference. One seed each.

## 2026-11-16: STRESS T4b lattice refinement vs corner error (result; design in the T4 entry; src/pieces/real/stress/t4b_refine.py)
ChessReD2K test, GT corners perturbed by d (as T4, 3 seeds, 918 boards per row), then `refine()` (sub-pixel fit of the 49 inner lattice corners + RANSAC homography; accepted fits replace the corners, rejected keep the start). BASE SquareNet unchanged.
| start error d | accepted | squares before -> after | exact boards before -> after | corner error vs annotation after (median; <=0.1; <=0.25 sq) | accepted fits still >0.25 sq from annotation |
|---|---|---|---|---|---|
| 0.25 sq | 87% | 93.1% -> 97.6% | 20.0% -> 68.6% | 0.25; 26%; 52% | 41% |
| 0.50 sq | 71% | 73.0% -> 79.0% | 0.3% -> 23.7% | 0.50; 8%; 18% | 75% |
Reading: refinement is worth a lot at the classification level (exact boards x3.4 from a 0.25-square start) but the corner error measured against the dataset's annotated outer corners does not shrink (median unchanged): the lattice the refinement locks to and the annotated corners disagree by about 0.2 square (the detector's own error histogram on ChessReD is bimodal: a mode at 0.05 and one at 0.23, consistent with a systematic annotation-vs-lattice offset), so the 'error' column is partly an annotation artefact, not a failure of the fit. From a 0.5-square start it only recovers 24% exact boards. Conclusion for the plan: a sub-square lattice refinement step is needed and gives most of the gain between 0.25 and 0.1; it needs an initial estimate within about 0.25 square (BoardNet median 0.23 on ChessReD, 0.5 or worse on ChessQ-like photos) and a validator that rejects wrong sub-lattices (13 of 31 ChessQ candidates were wrong).

## 2026-11-16: STRESS T2 / T3 / T5 RESULTS (designs above; ChessReD2K test, 306 photos, GT corners, orientation known, side rule lum; one seed per arm)
Training/eval deviations from the designs: epochs were r18 15 (not 20), ViT frozen 10, ViT fine-tuned 6 (batch 2 boards), all with the same data; the ViT-B was not run. ResNet-18 crops arm: `r18-current`; the earlier whole-board `SquareNet` (BASE) is a reference. Models: results/pieces/real/stress/t2/<name>_<cond>/ (checkpoints not committed).
**ChessReD test, all-64 (exact boards) per elevation bin, squares % in brackets**
| arm | all 306 | 20-30 deg (24) | 30-40 (122) | 40-50 (140) | 50-60 (19) |
|---|---|---|---|---|---|
| r18 headroom crop (current) | 90.5% (86.9-93.5) [99.8] | 58.3 [98.6] | 95.1 [99.9] | 95.0 [99.9] | 68.4 [99.3] |
| r18 tight crop | 89.2% (85.9-92.5) [99.7] | 58.3 [98.6] | 94.3 [99.9] | 92.1 [99.9] | 73.7 [99.5] |
| r18 upright crop | 94.1% (91.5-96.4) [99.8] | 70.8 [98.8] | 97.5 [99.9] | 97.9 [99.9] | 73.7 [99.3] |
| ViT-S fine-tuned (headroom) | 92.5% (89.2-95.4) [99.8] | 66.7 [99.0] | 94.3 [99.9] | 96.4 [99.9] | 84.2 [99.8] |
| ViT-S frozen (headroom) | 0% [73.7] | | | | |
Paired differences over photos (95% CI): upright - headroom: squares +0.06 (-0.01, +0.12), exact boards +3.6 points (+1.0, +6.5); tight - headroom: exact -1.3 (-4.9, +2.3); ViT-S ft - ResNet: squares +0.08 (+0.01, +0.15), exact +2.0 (-1.0, +5.2). On ChessReD every arm is at ceiling for squares; only exact boards separate them, and weakly.
**T2 LAO-elev (trained on elevation < 45 only, scored on the held-out >= 45 photos, n=67)**: ResNet-18 crops 99.0% squares / 67.2% exact (56.7-79.1) vs ViT-S fine-tuned 99.5% / 83.6% (74.6-92.5); full-data models 86.6% and 92.5%. Paired ViT - ResNet on the held-out photos: squares +0.47 (+0.12, +0.82), exact +16.4 points (+4.5, +28.4). The pretrained ViT loses 9 points of exact boards when the high angles are never seen, the ResNet loses 19. (The earlier SquareNet LAO-elev number, 70.1%, is on the same split.)
**T2 ChessQ (precise corners, 18 photos)**: ViT-S fine-tuned 89.6% vs ResNet-18 81.7% vs BASE 79.6%, frozen 57.1%, tight 74.0% (see the T1 correction above); 0/18 exact for all.
**T5 Fenit (122 kept photos of 153 fetched; dropped 31 with reasons in data/pieces/stress/fenit/gt.json: 8 empty/near-empty FENs, 1 name that is not a FEN, 3 no board label, 19 label/FEN disagreements)**, elevation bins by the corner-based estimator, GT corners = the dataset keypoints, all squares of the board:
| model | all (122) squares | exact | 0-45 deg (38) | 45-65 (51) | 65-91 overhead (33) | occupancy / colour / type (all) |
|---|---|---|---|---|---|---|
| BASE SquareNet | 92.5% (91.7-93.4) | 0 | 91.6 | 93.2 | 92.4 | 98.7 / 99.8 / 72.3 |
| r18 headroom | 92.5% (91.6-93.3) | 3 | 92.1 | 93.3 | 91.6 | 99.4 / 99.9 / 69.9 |
| r18 tight | 90.4% (89.1-91.6) | 1 | 88.9 | 91.7 | 89.9 | 98.9 / 99.6 / 61.8 |
| r18 upright (assumed f from the corners) | 95.1% (94.4-95.8) | 13 | 96.3 | 95.3 | 93.3 | 99.5 / 100 / 80.7 |
| ViT-S fine-tuned | 94.1% (93.4-94.9) | 4 | 94.3 | 94.4 | 93.6 | 99.6 / 100 / 76.2 |
| ViT-S frozen | 73.5% (70.8-76.6) | 0 | 69.7 | 76.0 | 73.8 | 83.8 / 90.1 / 44.6 |
(type = piece type among squares occupied in both truth and prediction with the colour right.) Paired over photos vs r18 headroom: upright squares +2.6 (+2.0, +3.2), exact +8.2 points (+1.6, +14.8); tight -2.1 (-2.9, -1.4); ViT-S ft +1.7 (+1.2, +2.2).
Readings: (1) occupancy and colour are solved (>= 99%) on a completely new board and set, in every elevation bin including overhead; the missing points are piece TYPE (62-87%), concentrated on kings, queens and knights (BASE recall on Fenit: K 42%, Q 39%, N 51%, k 15%, q 32%); (2) overhead (65-91 deg) is the worst bin for type (63-70%) because the piece tops all look alike from above; (3) the tight crop is worse than the headroom crop on the unseen set (-2.1 points, CI excludes 0) and at 20-30 / 40-50 deg; (4) the upright crop, aligned with each square's projected vertical, is the best arm on Fenit (+2.6 points, 13 exact boards vs 3) and on ChessReD exact boards (+3.6 points), at every elevation bin up to 65 deg; (5) the pretrained ViT fine-tuned helps unseen sets and unseen angles but not ChessReD in-distribution. Limits: one seed per arm, Fenit is ONE board and ONE piece set photographed in one flat, so its numbers are not a stand-in for many sets; the upright pose uses an estimated focal length (for Fenit from the corners; no EXIF); ChessReD test is at ceiling.

## 2026-11-16: STRESS T1 follow-up: why the corners fail on ChessQ, and how far off the detector is
**Causes of the 32 corner failures** (all photos where the automatic pipeline gave no usable corners: 19 returned nothing, 13 returned a wrong lattice; 3 of the 32 were then fixed by hand). Procedure: I viewed the 32 photos with the automatic quad drawn on them (contact sheets) and assigned ONE primary cause by eye (subjective; counts are indicative): **board style 12** (low-contrast or unusual squares: burl wood oleg x4, red/brown, green mat, grey/brown tournament boards, electronic board with a button strip x3), **border 9** (wide decorated/framed border or dark frame so that the playing area is not the outer outline: gab x3, framed wooden boards, ber-tiny with a thick black frame, dark-framed, susu), **crop 7** (a board corner outside the frame, or the near edge cut off: gab, oleg, ber-tiny, ber-electronic x2, small wooden), **markers 4** (printed coordinates / number labels around the squares: blue and black tournament boards). Camera angle was the primary cause of none of them (every ChessQ photo is oblique; hands and glasses occluding the board contribute in 3). Of the 13 wrong candidates the lattice refinement had accepted a wrong sub-lattice in all of them (markers 4, crop 3, style 3, border 3); of the 19 no-candidates: style 9, border 6, crop 4. Files: results/pieces/real/stress/chessq_fail_causes.json (ids -> cause).
**Detector corner error.** ChessReD2K test (2,078 photos, BoardNet at one scale, no refinement, error = max over the 4 corners in squares, ground-truth corners): median 0.23, 27% of boards <= 0.1 square, 73% <= 0.25, 100% <= 0.5 (results/pieces/real/base/eval/board_rows.json). ChessQ verified subset (21 photos): the raw single-scale BoardNet detection exists for 18 of the 21 and is within 0.1 square on 0 of them, within 0.25 on 4, within 0.55 on 11 and grossly wrong (> 4 squares) on 7; the multi-scale + refinement output for the 18 auto-correct photos defines the verified corners (error 0 by construction, so it is NOT an independent accuracy number). T4 says exact boards need <= 0.1 square, so the detector alone is far from enough: a sub-square refinement step is needed (T4b below tests it).

## 2026-11-15: STRESS T4 corner jitter and T6 hidden squares (BASE model, ChessReD2K test, GT corners)
**T4 design (before running):** perturb each of the 4 ground-truth corners of every test photo by a vector of length d = 0.1 / 0.25 / 0.5 square in a random direction on the board plane (mapped back through the true homography), 5 seeds (d = 0 once); true orientation kept; BASE SquareNet unchanged (it was trained with corner jitter of sigma 0.05 square, 15% of samples 0.15). Command: `src/pieces/real/stress/t4_jitter.py` (dibs job).
| corner error d | photos x seeds | squares right | exact boards |
|---|---|---|---|
| 0 | 306 | 99.85% (CI 99.77-99.91) | 92.8% (89.9-95.8) |
| 0.10 sq | 1,530 | 99.78% (99.75-99.82) | 90.1% (88.4-91.4) |
| 0.25 sq | 1,530 | 93.07% (92.70-93.45) | 19.6% (17.6-21.4) |
| 0.50 sq | 1,530 | 72.90% (72.26-73.51) | 0.3% (0.1-0.6) |
Reading: the classifier tolerates about 0.1 square of corner error and then falls off a cliff: 0.25 square (the real BoardNet's median max-corner error on ChessReD2K is 0.2 square) already costs 70 points of exact boards, 0.5 square (the hand-reading precision I could reach on ChessQ) leaves 73% of squares. Corner accuracy, not the backbone, is the first-order constraint of the per-square plan; the training jitter (0.05-0.15) is too small. Caveat: here all 4 corners move by the same d (harsher than a detector's typical single-corner error).
**T6 design (before running):** hidden square = a square behind a tall piece as seen from the camera (view direction from the estimated azimuth; shadow length = piece height / tan(estimated elevation); piece heights in squares K 2.0, Q 1.8, B 1.55, N 1.4, R 1.25, P 1.1: ASSUMED typical ratios); lateral half-width 0.5 square; pieces from the ground truth; predictions of the BASE eval with ground-truth corners. Command: `src/pieces/real/stress/t6_hidden.py` (CPU).
| squares | hidden behind a piece | other | n hidden / other |
|---|---|---|---|
| all | 99.56% (99.33-99.75) | 99.91% (99.85-99.97) | 6,664 / 12,920 |
| occupied | 98.87% (98.29-99.36) | 99.71% (99.50-99.87) | 2,480 / 3,814 |
| empty | 99.98% (99.93-100.00) | 100.00% | 4,184 / 9,106 |
By elevation (hidden / other accuracy): 15-30 deg 97.5% / 99.8% (635 hidden squares, 24 photos), 30-40 deg 99.8% / 100%, 40-50 deg 99.7% / 99.95%, 50-80 deg 100% / 99.3% (392 hidden squares, 20 photos).
Reading: hidden squares are measurably worse (0.35 points; occupied hidden squares 98.9% vs 99.7%) and the penalty is concentrated at low camera elevations (97.5% below 30 deg); at 99%+ overall it is a small effect on ChessReD but it is where a low-angle camera loses squares. Limits: heights assumed, hidden-set definition geometric (no visibility check), the BASE model is near ceiling on this set.

## 2026-11-15: STRESS TESTS of the core approach (corners -> homography -> per-square classifier): T1 unseen sets (ChessQ Test)  (design + result; T2-T6 below)
Purpose: decide whether the per-square plan (with a pretrained ViT) is sound before building the multi-set dataset. T1 design (written before scoring, in this entry): the real-trained BASE models (BoardNet and SquareNet, ImageNet init, ChessReD2K train only, never saw ChessQ) are run zero-shot on ChessQ Test (HF `joelseytre/chessq-test`, CC BY-NC 4.0; 50 photos, 15 sets; photos fetched with src/pieces/real/fetch_chessq.py and stored locally, never committed). Labels = the dataset's 64 `labels` (FEN order a8..h1, classes identical to ours).
**Corners, two ways.** (a) fully automatic: BoardNet at 4 zoom levels x flip, each candidate refined with `refine.py` (sub-pixel X-corner fit + RANSAC lattice, accepted at >= 25 of 49 inner corners and RMS <= 0.06 sq, geometry sanity: convex, angles 35-145 deg, area >= 6%): 31 of 50 photos give a candidate; (b) verified by eye: I drew each candidate lattice on the photo (overlay sheets) and kept it only if the grid sat on the squares: 18 photos (so the automatic pipeline is right on 18/50 = 36%, wrong on 13, nothing on 19); for 3 more photos (0008, 0010, 0011) I read the 4 corners off gridded views by hand (precision about +-0.3 square, not refined) and checked the overlay; the other 29 photos have NO verified corners (the lattice refinement accepts wrong sub-lattices on repetitive boards, and hand-reading precision was too poor within the time) and are excluded from the verified score. Verified set = 21 photos (8 sets: chessbar 5, google-brown 2, google-green 1, susu 4, wooden 3, ber-tiny 3, gab 2, oleg 1; markers present 14 / absent 7). Files: results/pieces/real/stress/chessq_{auto,corners_final,verified_ids,hand_quads}.json, overlay sheets in data/pieces/stress/chessq/.
**Orientation (which corner is a1), two ways.** (i) automatic: among the 4 rotations take the two where the light squares are lighter than the dark ones on the h1/a1 diagonal pattern (a1 dark, h1 light for White) and pick the one with White's pieces (lighter predicted cluster) nearer rank 1; (ii) best of 4 rotations by occupancy agreement with the labels: OPTIMISTIC (uses ground truth). Side colours: predicted-luminance rule (lighter piece cluster = White).

Result (BASE, per-square 13 classes; squares % with 95% bootstrap CI over photos; exact = all 64 right):
| corners | orientation | photos | squares right | exact boards | mean wrong squares |
|---|---|---|---|---|---|
| automatic, all 50 photos (no corners = all wrong) | (i) automatic rule | 50 | 41.5% (30.8-51.7) | 0/50 | 37.4 |
| automatic, all 50 | (ii) best of 4 (optimistic) | 50 | 42.2% (32.1-52.1) | 0/50 | 37.0 |
| verified by eye, 21 photos | (i) automatic rule | 21 | 73.8% (64.7-81.4) | 0/21 | 16.8 (11.9-22.6) |
| verified by eye, 21 photos | (ii) best of 4 (optimistic) | 21 | 74.9% (66.6-82.2) | 0/21 | 16.1 (11.4-21.4) |
Published, fully automatic, no hints, all 50 photos (benchmark/metrics.json): paper_small 72.5% squares / 6% exact, paper_large 83.4% / 18%, v4_lite 94.9% / 30%, v4_large 96.8% / 52%. Different photo subsets (ours: 21 verified), so only indicative: our ChessReD-only model on verified corners (73.8%) is at the level of the weakest published model and has no exact board.
Detail (verified, rule (i)): per-class recall empty 88.7%, P 44%, p 42%, N 33%, n 29%, B 33%, b 50%, R 57%, r 42%, Q 32%, q 22%, K 57%, k 38%. By set: chessbar 92.2% (n=5), google-brown 93.8% (2), google-green 92.2% (1), ber-tiny 70.8% (3), wooden 72.4% (3), susu-black-grey-framed 65.6% (4), gab 46.9% (2), oleg 23.4% (1); markers present 78.3% (14 photos), absent 64.7% (7). The orientation rule agrees with best-of-4 on 81% of the verified photos. Reading (CORRECTED 2026-11-16, see the next paragraph): the 21 'verified' photos mix two kinds of corners. Splitting them: the 18 photos whose corners are the refined automatic lattice (sub-pixel, checked by eye) score BASE 79.6% (CI 73.6-85.4), 0/18 exact; ResNet-18 crops 81.7%; ViT-S fine-tuned 89.6% (CI 85.4-93.1); frozen DINOv2 57.1%; tight crop 74.0%. The 3 hand-read photos (0008, 0010 = gab, 0011 = oleg; corners good to only about +-0.3 square, 0011 visibly off on the overlay) score about 39-47% for every model: with T4 in mind (0.25-0.5 square of corner error costs 7-27 points of squares on a model that is otherwise at 99.8%) that is a corner artefact, NOT evidence that carved wooden sets fail. The per-set numbers above for gab/oleg (and the statement 'carved wooden sets drop to 23-47%') are therefore withdrawn: carved sets were only ever scored with imprecise hand corners. Clean per-set numbers (ViT-S, refined corners): chessbar 95-98% (n=5), google-brown 95-97% (2), google-green 95% (1), ber-tiny 83-95% (3), susu 81-91% (4), wooden 67-83% (3). Empty-square recall of only 89% (BASE, all 21) means the model hallucinates pieces on busy boards.
Limits: n=21 photos with about 3-5 per set, so set-level numbers are anecdotes; verified corners are my hand check (documented above), 29 photos unscored; ChessQ includes photos the published models also find hard.

## 2026-11-15: PHASE 2 SUMMARY: do generated views close the leave-angles-out gap? (arms: real only / R1 homography / R1-equal / R3 ViewCrafter)
All numbers: ChessReD2K TEST photos evaluated once per arm, 95% bootstrap CIs over photos, one seed; per-square % and all-64 boards % with ground-truth corners, all-64 with BoardNet-detected corners. Training photos and views come only from the TRAIN split; no render or synthetic-pretrained weight anywhere. Views added per arm: R1 = homography views of ALL arm-allowed train photos steered to the held-out angles (LAO-elev +2,102, LAO-az +686, full +2,880); R1-equal = homography views of the SAME 140/40/240 photos and camera trajectories as the ViewCrafter clips (+1,116 / +302 / +1,902); R3 = ViewCrafter_25_512 frames of those clips (+792 / +255 / +1,422 accepted of 1,120 / 320 / 1,920 candidates). R1 arms use the 0.25-square view filter, R1-equal and R3 the 0.5-square one.

| arm | held-out test set | n | per-square GT corners | all-64 boards GT corners | all-64 boards detected corners |
|---|---|---|---|---|---|
| **LAO-elev: train < 45 deg** | | | | | |
| BASE reference (all photos) | elev >= 45 | 67 | 99.8 (99.6-99.9) | 88.1 (80.6-95.5) | 92.5 (86.5-98.5) |
| LAO-elev real only | elev >= 45 | 67 | 99.0 (98.4-99.4) | 70.1 (58.2-80.6) | 71.6 (59.7-80.6) |
| R1 homography (all LAO photos) | elev >= 45 | 67 | 99.3 (98.7-99.7) | 80.6 (71.6-89.6) | 85.1 (76.1-92.5) |
| R1-equal homography (bulk photos) | elev >= 45 | 67 | 99.2 (98.7-99.6) | 76.1 (65.7-85.1) | 70.1 (59.7-80.6) |
| R3 ViewCrafter | elev >= 45 | 67 | 99.1 (98.6-99.5) | 68.7 (58.2-79.1) | 71.6 (61.2-82.1) |
| BASE reference (all photos) | elev >= 48 | 39 | 99.7 (99.5-99.9) | 84.6 (71.8-94.9) | 89.7 (79.5-97.4) |
| LAO-elev real only | elev >= 48 | 39 | 98.4 (97.7-99.1) | 56.4 (41.0-71.8) | 59.0 (43.6-74.4) |
| R1 homography (all LAO photos) | elev >= 48 | 39 | 98.9 (98.2-99.5) | 69.2 (53.8-82.1) | 76.9 (64.1-89.7) |
| R1-equal homography (bulk photos) | elev >= 48 | 39 | 98.7 (97.9-99.4) | 61.5 (46.2-74.4) | 56.4 (41.0-71.8) |
| R3 ViewCrafter | elev >= 48 | 39 | 98.8 (98.2-99.4) | 61.5 (46.2-76.9) | 59.0 (41.0-71.9) |
| **LAO-az: train White half** | | | | | |
| BASE reference (all photos) | Black half (az 90-270) | 149 | 99.9 (99.8-99.9) | 92.6 (87.9-96.6) | 94.0 (89.9-97.3) |
| LAO-az real only | Black half (az 90-270) | 149 | 99.1 (98.8-99.3) | 68.5 (61.1-75.8) | 69.8 (61.7-77.2) |
| R1 homography (all LAO photos) | Black half (az 90-270) | 149 | 99.4 (99.2-99.6) | 77.9 (71.1-83.9) | 80.5 (74.5-86.6) |
| R1-equal homography (bulk photos) | Black half (az 90-270) | 149 | 99.0 (98.7-99.3) | 66.4 (58.4-74.5) | 73.8 (66.4-80.5) |
| R3 ViewCrafter | Black half (az 90-270) | 149 | 99.1 (98.8-99.3) | 67.1 (58.4-74.5) | 69.1 (61.1-76.5) |
| **full data** | | | | | |
| BASE (all train photos) | all test | 306 | 99.8 (99.7-99.9) | 90.5 (86.9-93.5) | 92.5 (89.5-95.1) |
| R1-full homography | all test | 306 | 99.8 (99.7-99.9) | 92.8 (89.9-95.4) | 92.8 (89.9-95.4) |
| R1-equal-full homography | all test | 306 | 99.7 (99.6-99.8) | 87.3 (83.7-90.8) | 90.8 (87.6-93.8) |
| R3-full ViewCrafter | all test | 306 | 99.7 (99.6-99.8) | 85.0 (81.0-88.9) | 84.0 (80.1-87.9) |
| BASE (all train photos) | elev >= 45 | 67 | 99.8 (99.6-99.9) | 88.1 (80.6-95.5) | 92.5 (86.5-98.5) |
| R1-full homography | elev >= 45 | 67 | 99.9 (99.7-100.0) | 91.0 (83.6-97.0) | 89.6 (80.6-95.6) |
| R1-equal-full homography | elev >= 45 | 67 | 99.6 (99.4-99.8) | 80.6 (70.1-89.6) | 85.1 (76.1-92.5) |
| R3-full ViewCrafter | elev >= 45 | 67 | 99.6 (99.4-99.8) | 77.6 (67.2-88.1) | 82.1 (73.1-91.0) |
| BASE (all train photos) | Black half (az 90-270) | 149 | 99.9 (99.8-99.9) | 92.6 (87.9-96.6) | 94.0 (89.9-97.3) |
| R1-full homography | Black half (az 90-270) | 149 | 99.9 (99.8-100.0) | 94.0 (89.9-98.0) | 93.3 (88.6-97.3) |
| R1-equal-full homography | Black half (az 90-270) | 149 | 99.8 (99.7-99.9) | 89.9 (84.6-94.6) | 94.6 (90.6-98.0) |
| R3-full ViewCrafter | Black half (az 90-270) | 149 | 99.7 (99.6-99.9) | 88.6 (83.2-93.3) | 87.9 (82.6-92.6) |

Figures (feh-ready PNGs, boards fully right with CIs): results/pieces/real/fig_heldout_elev.png, fig_heldout_az.png, fig_full.png (arms side by side on the held-out and full test sets), fig_elev_bins.png and fig_az_bins.png (per elevation / azimuth bin, n shown), fig_generated_examples.png (ViewCrafter frames with projected grid and FEN, elevation and azimuth clips).

**Honest reading.**
1. The LAO gaps are real and large: leaving out the steeper (>= 45 deg) photos costs 18 points of fully right boards (88.1% -> 70.1%), leaving out the Black-half azimuths 24 points (92.6% -> 68.5%), with per-square accuracy still about 99%.
2. Plain homography views of training photos help most: R1 recovers about half of the elevation gap (>= 45 deg: 70.1% -> 80.6%; >= 48 deg: 56.4% -> 69.2%) and about 9 points of the azimuth gap (68.5% -> 77.9%). Caveats: CIs overlap with both the LAO baseline and BASE, R1 sees about 1.0-1.4x the optimiser steps of the baselines, one seed.
3. ViewCrafter frames, at equal source photos and trajectories, do NOT beat the homography control and do not close either gap: LAO-elev 68.7% (>= 45) vs 76.1% for R1-equal and 70.1% real only; LAO-az 67.1% vs 66.4% (R1-equal) and 68.5% real only; on the full-data model R3-full is worse than BASE (85.0% vs 90.5% of boards, >= 45 deg 77.6% vs 88.1%), i.e. generated frames added noise for the seen angles. Differences between R1-equal and R3 are inside the CIs for LAO-elev / LAO-az but the full-data drop is the clearest effect (CIs 81.0-88.9 vs 86.9-93.5).
4. What we cannot say: whether better-labelled or higher-resolution generative views would help (frames are 512x320 and their labels disagree with the detector by up to 0.5 square, 26% of the long elevation clips by more than 1 square); whether the homography gain would survive a second seed; nothing here tests other boards or piece sets.
Not done: R2 (depth reprojection; its pose problem on 2 of 10 photos was not fixed), the user's own multi-angle photos (not provided).

## 2026-11-15: Phase 2 R3, ViewCrafter bulk set: label check, and R3-LAO-elev (design: entry below)
**Bulk run:** 240 clips of ViewCrafter_25_512 on a Colab A100 (about 60 s and 20 GB peak per 25-frame clip, 0 failures; DONE 13:05 UTC 14 Nov), from 240 TRAIN photos (src/views/bulk_manifest.json). **Label check** (`src/pieces/real/vc_check.py`, BASE BoardNet; corner error = max over the 4 corners in squares between the detected board and the board plane projected through the frame's camera, best of 4 rotations; per-frame data results/pieces/real/views/vc_bulk_all.json): BoardNet's own floor on the unmodified 512x320 input frame (k=0) is 0.24 sq median, so 0.5 sq is the acceptance tolerance used for training (0.25 is shown for reference).

| group | target | clips | frames (k=0..24) | accepted <=0.25 sq | <=0.5 sq | >1 sq | median err (sq) | k=3..24 step 3: <=0.5 sq |
|---|---|---|---|---|---|---|---|---|
| full | az_m45 | 15 | 375 | 27% | 86% | 13% | 0.29 | 83% |
| full | az_p45 | 15 | 375 | 38% | 84% | 13% | 0.27 | 80% |
| full | elev_m15 | 15 | 375 | 39% | 93% | 5% | 0.27 | 92% |
| full | elev_p20 | 15 | 375 | 25% | 82% | 11% | 0.30 | 78% |
| lao_az | az_m90 | 23 | 575 | 24% | 80% | 13% | 0.31 | 78% |
| lao_az | az_p90 | 17 | 425 | 30% | 75% | 20% | 0.30 | 75% |
| lao_elev | elev_p20 | 70 | 1750 | 23% | 84% | 8% | 0.32 | 81% |
| lao_elev | elev_to80 | 70 | 1750 | 25% | 63% | 26% | 0.33 | 58% |
| **lao_elev (all)** | | 140 | 3500 | 24% | 74% | 17% | 0.32 | 69% |
| **lao_az (all)** | | 40 | 1000 | 26% | 78% | 16% | 0.31 | 77% |
| **full (all)** | | 60 | 1500 | 32% | 86% | 11% | 0.28 | 84% |


Reading: frames follow the requested camera well for small moves and degrade along the trajectory (frame 3: 48% within 0.25 sq, frame 24: 7%; median error 0.25 -> 0.66 sq). Elevation +20 deg and -15 deg clips are the most reliable (82-93% of frames within 0.5 sq); the long rise to about 80 deg is the weakest (63% within 0.5 sq, 26% of frames more than 1 square off); azimuth +-90 clips are better than the first samples suggested (75-80% within 0.5 sq, 13-20% more than 1 sq off). Examples with the projected grid and FEN letters: results/pieces/real/fig_generated_examples.png and results/pieces/real/views/vc_samples_sheet_*.jpg, vc_bulk_all_sheet_*.jpg (not committed: derived from ChessReD).

**R3-LAO-elev** (LAO-elev recipe + 792 accepted frames from the 140 `lao_elev` clips = frames 3,6,...,24 within 0.5 sq of the LAO-elev BoardNet's detection; 1,120 candidates): per-square % / all-64 boards % (GT corners), 95% CIs.

| test subset | BASE | LAO-elev real only | R1 (2.1k homography views) | R1-equal (1.1k homography views, same photos) | R3 (792 ViewCrafter frames, same photos) | R3 all-64 detected corners |
|---|---|---|---|---|---|---|
| elev >= 45 (n=67) | 99.8 (99.6-99.9) / 88.1 (80.6-95.5) | 99.0 (98.4-99.4) / 70.1 (58.2-80.6) | 99.3 (98.7-99.7) / 80.6 (71.6-89.6) | 99.2 (98.7-99.6) / 76.1 (65.7-85.1) | 99.1 (98.6-99.5) / 68.7 (58.2-79.1) | 71.6 (61.2-82.1) |
| elev >= 48 (n=39) | 99.7 (99.5-99.9) / 84.6 (71.8-94.9) | 98.4 (97.7-99.1) / 56.4 (41.0-71.8) | 98.9 (98.2-99.5) / 69.2 (53.8-82.1) | 98.7 (97.9-99.4) / 61.5 (46.2-74.4) | 98.8 (98.2-99.4) / 61.5 (46.2-76.9) | 59.0 (41.0-71.9) |

Reading: ViewCrafter frames do NOT close the LAO-elev gap in this setup: >= 45 deg boards 70.1% (real only) -> 68.7% (R3), >= 48 deg 56.4% -> 61.5%, both inside the CIs, whereas homography views of the same photos gave 76.1% / 61.5% and R1 (more photos and views) 80.6% / 69.2%. Overall test boards fall 83.3% (R3) vs 87.3% (LAO-elev): the seen angles are not helped either. Plausible reasons (not tested): the frames are 512x320 (board squares about 25-40 px against 100+ in the real photos), and the label noise (BoardNet disagrees with the projected grid by up to 0.5 sq in the kept frames). One seed.

## 2026-11-14: Phase 2 R3 (ViewCrafter frames) and R1-equal (DESIGN, written before the R3 and R1-equal runs)
Question: do generative views (ViewCrafter_25_512 on Colab, A100, about 60 s per 25-frame clip) help more than plain homography views, with the SAME source photos? Bulk set (src/views/bulk_inputs.py, src/views/bulk_manifest.json): 240 clips from TRAIN photos: 140 LAO-elev photos (elevation < 45; half `elev_to80`, half `elev_p20`), 40 LAO-az photos (White half; azimuth +-90 toward the Black half), 60 general photos (elev_p20 / elev_m15 / az_p45 / az_m45). This mix was rebalanced after checking the first sample clips: elevation clips follow the requested camera (projected grid stays on the board), azimuth clips drift (see the sample check entry).
Frames: every 3rd frame from 3 to 24 (8 per clip; frame 0 is the input and 1-2 are near duplicates). Label = board plane projected through the frame's camera (DUSt3R point cloud, RANSAC plane, corner rays); a frame is kept only if the arm's BoardNet detects the board within 0.5 square of the projected corners (0.5, not the 0.25 of R1, because on the unmodified 512x320 input frame BoardNet's own median error is already 0.24-0.26 sq).
Arms: R3-LAO-elev (LAO-elev recipe + frames of the 140 `lao_elev` clips, scored on real test photos >= 45 and >= 48 deg), R3-LAO-az (+ frames of the 40 `lao_az` clips, scored on the Black half), R3-full (+ frames of all 240 clips, scored on all 306 test photos). Recipe as R1 (epochs halved: BoardNet 10, SquareNet 20; not tuned; best epoch on real validation photos with the arm's angle filter).
R1-equal (equal-source control): homography views of the SAME source photos at the camera trajectory of each clip (elevation e0 + |d_theta| k/24, azimuth az0 + d_phi k/24, k = 3..24 step 3; sign convention for azimuth assumed) with the same 0.5-square filter: R1eq-LAO-elev, R1eq-LAO-az (R1eq-full only if time).
Reported: the arm x test-set table (per-square and all-64 boards, CIs, n), per-bin figures. Limits stated in advance: one seed; ViewCrafter frames are 512x320 (board squares are about 25-40 px, the real photos have about 100+), so resolution differs from the real photos; the frames' labels are only as good as ViewCrafter's adherence to the camera, which the filter checks only through BoardNet; Colab outputs are pulled in batches, so a group may be partial when an arm is trained (the number of clips used is reported).

## 2026-11-14: Phase 2 R1 results (homography views), LAO-elev and LAO-az (design: entry below)
Commands: `src/pieces/real/run_r1.sh lao_elev|lao_az` (+ `r1_views.py`), reports `real_report.py`. Views: LAO-elev +2,102 (1.78 per photo), LAO-az +686 (0.96 per photo); real validation photos unchanged. Cells are per-square % / all-64 boards % with 95% bootstrap CIs, GT corners; the last column all-64 with detected corners.

| Test subset | BASE (all photos, reference) | LAO real only | R1 (LAO + homography views) | R1 all-64, detected corners |
|---|---|---|---|---|
| R1-LAO-elev, test elev >= 45 (n=67) | 99.8 (99.6-99.9) / 88.1 (80.6-95.5) | 99.0 (98.4-99.4) / 70.1 (58.2-80.6) | 99.3 (98.7-99.7) / 80.6 (71.6-89.6) | 85.1 (76.1-92.5) |
| R1-LAO-elev, test elev >= 48 (n=39) | 99.7 (99.5-99.9) / 84.6 (71.8-94.9) | 98.4 (97.7-99.1) / 56.4 (41.0-71.8) | 98.9 (98.2-99.5) / 69.2 (53.8-82.1) | 76.9 (64.1-89.7) |
| R1-LAO-az, test Black half (n=149) | 99.9 (99.8-99.9) / 92.6 (87.9-96.6) | 99.1 (98.8-99.3) / 68.5 (61.1-75.8) | 99.4 (99.2-99.6) / 77.9 (71.1-83.9) | 80.5 (74.5-86.6) |
| R1-LAO-az, seen White half (n=157) | 99.7 (99.6-99.9) / 88.5 (83.4-93.0) | 99.5 (99.3-99.7) / 80.9 (74.5-87.3) | 99.5 (99.2-99.7) / 75.2 (68.8-81.5) | 73.9 (66.9-80.9) |

Reading: homography views of training photos recover part of the held-out-angle gap. LAO-elev, >= 45 deg: boards 70.1% -> 80.6% (BASE 88.1%); >= 48 deg: 56.4% -> 69.2% (BASE 84.6%). LAO-az, Black half: 68.5% -> 77.9% (BASE 92.6%). CIs overlap with both the LAO baseline and BASE (n = 39-149), so these are encouraging, not conclusive. Confounds stated in the design: R1 sees about 1.0-1.4x the optimiser steps of the LAO baselines and the real photos about half as often; in LAO-az the seen White half drops (80.9% -> 75.2% boards), i.e. the large-azimuth views (which smear pieces) cost something on the angles they were not meant for. One seed.

## 2026-11-14: Phase 2, R1 = BASE/LAO recipes plus homography views of TRAIN photos (DESIGN, written before any R1 run)
Question: do plain homography views of real training photos, steered toward the held-out angles, close the LAO gaps (RESULTS entries LAO-elev / LAO-az) or help the full-data model? Code: src/pieces/real/r1_views.py, run_r1.sh, data_real.get_item (views are warped online from the 1536 px cache; only parameters are stored: results/pieces/real/r1_<arm>_views.json).
Arms and view sources (all views come from TRAIN photos only; val and test photos get no views):
| Arm | train photos | generated views (up to 4 candidates per photo, at most 2 kept) | scored on (real test photos, evaluated once) |
|---|---|---|---|
| R1-LAO-elev | elevation < 45 deg (1,182) | virtual camera elevation U(50, 78), azimuth +-U(0,25) from the source | elevation >= 45 (n=67) and >= 48 (n=39) |
| R1-LAO-az | White half (712) | virtual azimuth U(100, 260) (Black half), elevation source +-5 | Black half (n=149) |
| R1-full | all train photos (1,442) | elevation U(25, 75), azimuth +-U(0, 40) | all 306; per-angle bins |
Filter: a candidate is kept only if the arm's BoardNet (the LAO arms use the LAO board models, which never saw the held-out angles) detects the board in the warped view within 0.25 square of the projected corners (best of 4 rotations). Acceptance: LAO-elev 2,102 of 4,728 candidates (1.78 views/photo), LAO-az 686 of 2,848 (0.96/photo); R1-full: see its entry.
Recipe: identical to BASE/LAO except epochs halved (BoardNet 10, SquareNet 20) because the train set is about 2-3x larger (about 1.0-1.4x the optimiser steps of the baselines; the real photos are therefore seen about half as often). Settings are not tuned; model selection on real validation photos with the same angle filter. Metrics as in the BASE entry (per-square, all-64, corner error; GT and detected corners; bootstrap CIs; one seed). Honest caveats fixed now: a plane homography skews pieces (they are not re-rendered), so views teach the board geometry better than piece appearance; the LAO-az views rotate up to 180 deg, which smears pieces strongly.

## 2026-11-14: LAO-az, trained only on photos from the White half (azimuth < 90 or >= 270), tested on the held-out Black half (design: entry below)
Command: `src/pieces/real/run_real.sh lao_az` (712 train photos), report `src/pieces/real/real_report.py` · Output: results/pieces/real/lao_az/, report_lao_az.json. Test evaluated once. % with 95% bootstrap CI over photos.

| Test subset | n | per-square GT: BASE | LAO-az | all-64 GT: BASE | LAO-az | all-64 detected: BASE | LAO-az | corner err median (sq): BASE | LAO-az |
|---|---|---|---|---|---|---|---|---|---|
| Black half (held out) | 149 | 99.9 (99.8-99.9) | 99.1 (98.8-99.3) | 92.6 (87.9-96.6) | 68.5 (61.1-75.8) | 94.0 (89.9-97.3) | 69.8 (61.7-77.2) | 0.223 | 0.191 |
| White half (seen) | 157 | 99.7 (99.6-99.9) | 99.5 (99.3-99.7) | 88.5 (83.4-93.0) | 80.9 (74.5-87.3) | 91.1 (86.6-95.5) | 84.1 (78.3-89.2) | 0.219 | 0.170 |
| all test | 306 | 99.8 (99.7-99.9) | 99.3 (99.1-99.5) | 90.5 (86.9-93.5) | 74.8 (70.3-79.4) | 92.5 (89.5-95.1) | 77.1 (72.2-81.4) | 0.221 | 0.180 |
Reading: the unseen half of the azimuths costs 24 points of fully correct boards (92.6% -> 68.5%, CIs 87.9-96.6 vs 61.1-75.8) at 99.1% per square; the weakest held-out bins are az 180-225 (48.5%, n=33) and az 90-135 (60.0%, n=40). Caution: LAO-az also trains on HALF the photos, and its seen White half is itself lower than BASE (80.9% vs 88.5% of boards), so part of the gap is data quantity, not only azimuth; the clean azimuth effect is the difference between the held-out and the seen half within LAO-az (68.5% vs 80.9%, about 12 points). One seed.

## 2026-11-14: Generated views of 10 real TRAINING photos: homography control vs depth reprojection, label agreement
Code: src/pieces/real/{views,depth_views,gen_views,view_check,view_sheet}.py (depth model: Depth Anything V2 Small, Apache-2.0, fitted to the board plane) · Photos: 10 ChessReD2K train photos spread over elevation (ids in results/pieces/real/views/view_check.json) x 7 views (+20, 80 absolute, -15 deg elevation; azimuth +-45, +-90) x 2 methods = 140 views · Check: the real-trained BASE BoardNet (never saw these views) detects the board corners in each generated view; agreement = max corner error in squares against the corners PROJECTED through the requested camera (the labels). The photos' FEN never changes; labels = board plane through the requested camera (exact for the homography method by construction; exact for depth reprojection only if the reprojection follows the geometry).

| method | view | n | accepted (<=0.25 sq) | median corner err (sq) | mean hole fraction |
|---|---|---|---|---|---|
| homography | az+45 | 10 | 80% | 0.19 | - |
| homography | az+90 | 10 | 30% | 0.327 | - |
| homography | az-45 | 10 | 70% | 0.241 | - |
| homography | az-90 | 10 | 30% | 0.387 | - |
| homography | elev+20 | 10 | 100% | 0.09 | - |
| homography | elev-15 | 10 | 60% | 0.226 | - |
| homography | elev80 | 10 | 100% | 0.121 | - |
| homography | ALL | 70 | 67% | 0.173 | - |
| depth | az+45 | 10 | 20% | 0.294 | 0.31 |
| depth | az+90 | 10 | 0% | 0.513 | 0.39 |
| depth | az-45 | 10 | 10% | 0.334 | 0.3 |
| depth | az-90 | 10 | 10% | 0.568 | 0.4 |
| depth | elev+20 | 10 | 40% | 0.352 | 0.14 |
| depth | elev-15 | 10 | 40% | 0.467 | 0.4 |
| depth | elev80 | 10 | 50% | 0.309 | 0.15 |
| depth | ALL | 70 | 24% | 0.399 | 0.3 |
sheets written

Summary (70 views per method; acceptance tolerance 0.25 square): homography 67% accepted, 94% within 0.5 sq, 1% above 1 sq (median 0.17 sq, i.e. BoardNet's own error on warped photos); depth reprojection 24% accepted, 60% within 0.5 sq, 24% above 1 sq (median 0.40 sq), the gross failures concentrated in 2 photos (8675: 7 of 7 views, 2787: 4 of 7).
Contact sheets (grid + FEN letters overlaid; green = White, cyan = Black): results/pieces/real/views/sheet_homography_{0,1}.jpg, sheet_depth_{0,1}.jpg, 5 photos per sheet, 7 views per row; first-pass sheets sheet_homography.jpg / sheet_depth.jpg (6 photos). Not committed (derived from ChessReD).
Notes: (a) the homography control never moves a piece, so pieces are skewed (tall pieces smear sideways at |azimuth change| >= 45 deg; elevation +20 and 80 look plausible), nothing is hallucinated or dropped; (b) depth reprojection keeps the board and gives pieces some depth, but leaves holes (14-40% of pixels, filled with Telea inpainting, which smears the table into streaks), double edges on pieces, and fails geometrically on some photos (the board rendered displaced from the projected grid: probably a non-orthonormal pose from a wrong focal estimate, not fixed); (c) generative (ViewCrafter): not run locally (needs >= 13.8 GB; a Colab notebook is prepared, see the README).
Limits: 10 photos, one BoardNet; "accepted" mixes label error with BoardNet error on out-of-distribution (warped / inpainted) images, so it is a lower bound on label correctness.

## 2026-11-14: LAO-elev, trained only on photos with elevation < 45 deg, tested on held-out steeper photos (design: entry below)
Command: `src/pieces/real/run_real.sh lao_elev` (same recipe as BASE; train 1,180-ish train photos with elevation < 45, validation photos with the same filter), report `src/pieces/real/real_report.py` · Output: results/pieces/real/lao_elev/, report_lao_elev.{json,md}. Test photos evaluated once. Values are % (95% bootstrap CI over photos) unless noted.

| Test subset | n | per-square GT corners: BASE | LAO-elev | all-64 GT: BASE | LAO-elev | all-64 detected: BASE | LAO-elev | corner err median (sq): BASE | LAO-elev |
|---|---|---|---|---|---|---|---|---|---|
| elev >= 45 (held out) | 67 | 99.8 (99.6-99.9) | 99.0 (98.4-99.4) | 88.1 (80.6-95.5) | 70.1 (58.2-80.6) | 92.5 (86.5-98.5) | 71.6 (59.7-80.6) | 0.144 | 0.107 |
| elev >= 48 (held out) | 39 | 99.7 (99.5-99.9) | 98.4 (97.7-99.1) | 84.6 (71.8-94.9) | 56.4 (41.0-71.8) | 89.7 (79.5-97.4) | 59.0 (43.6-74.4) | 0.125 | 0.086 |
| elev < 45 (seen angles) | 239 | 99.8 (99.7-99.9) | 99.8 (99.7-99.9) | 91.2 (87.4-94.6) | 92.1 (88.3-95.0) | 92.5 (88.7-95.4) | 88.3 (84.1-92.1) | 0.229 | 0.207 |
| all test | 306 | 99.8 (99.7-99.9) | 99.6 (99.5-99.7) | 90.5 (86.9-93.5) | 87.3 (83.3-90.5) | 92.5 (89.5-95.1) | 84.6 (80.4-88.2) | 0.221 | 0.197 |
Reading: new, steeper angles are NOT free. On the held-out >= 45 deg photos per-square accuracy only drops from 99.8% to 99.0%, but the share of fully correct boards drops from 88% to 70% (>= 48 deg: 85% to 56%); the 50-60 deg bin falls to 37% of boards (n=19). The seen angles (< 45 deg) stay at 92% of boards (BASE 91%). The board-corner error is not worse (0.11 vs 0.14 sq median on >= 45 deg), so the loss is in square classification at the unseen viewpoint (pieces seen from higher up look different), which is what extra training views should fix. Limits: one seed; n = 67 / 39 test photos, CIs are wide (BASE vs LAO-elev CIs for all-64 overlap slightly at >= 45 deg; the >= 48 deg drop is the clearest).

## 2026-11-14: BASE, real-photo-only BoardNet + SquareNet on ChessReD2K, overall and per angle (design: entry below)
Commands: `src/pieces/real/run_real.sh base` (BoardNet 20 epochs, SquareNet 40 epochs, ImageNet init, best epoch on val), `src/pieces/real/real_report.py` · Output: results/pieces/real/base/, report_base.{json,md}. Test split evaluated once (306 photos); numbers are % with 95% bootstrap CI over photos; "detected" = BoardNet corners, a1 orientation from the labels.

### base
| group | n | acc GT corners | all-64 GT | acc detected | all-64 detected | corner err median (sq) | corners <=0.1 sq | <=0.25 sq |
|---|---|---|---|---|---|---|---|---|
| all test | 306 | 99.8 (99.7-99.9) | 90.5 (86.9-93.5) | 99.8 (99.8-99.9) | 92.5 (89.5-95.1) | 0.221 (0.214-0.229) | 24% | 79% |
| elev 20-30 | 24 | 98.8 (98.0-99.5) | 58.3 (37.5-75.0) | 99.0 (98.4-99.6) | 62.5 (41.7-79.2) | 0.261 (0.229-0.281) | 12% | 38% |
| elev 30-40 | 122 | 99.9 (99.9-100.0) | 95.9 (92.6-99.2) | 100.0 (99.9-100.0) | 97.5 (95.1-100.0) | 0.233 (0.227-0.242) | 14% | 71% |
| elev 40-50 | 140 | 99.9 (99.8-100.0) | 93.6 (89.3-97.1) | 99.9 (99.8-100.0) | 94.3 (90.0-97.9) | 0.207 (0.168-0.217) | 34% | 89% |
| elev 50-60 | 19 | 99.5 (99.1-99.8) | 73.7 (52.6-94.7) | 99.8 (99.4-100.0) | 84.2 (63.2-100.0) | 0.144 (0.086-0.208) | 32% | 100% |
| elev 60-70 (n<15) | 1 | 100.0 (100.0-100.0) | 100.0 (100.0-100.0) | 100.0 (100.0-100.0) | 100.0 (100.0-100.0) | 0.192 (0.192-0.192) | 0% | 100% |
| az 0-45 | 36 | 99.8 (99.6-100.0) | 91.7 (80.6-100.0) | 99.9 (99.7-100.0) | 94.4 (86.1-100.0) | 0.237 (0.172-0.249) | 31% | 69% |
| az 45-90 | 35 | 99.9 (99.7-100.0) | 91.4 (82.9-100.0) | 99.9 (99.8-100.0) | 94.3 (85.7-100.0) | 0.216 (0.152-0.228) | 14% | 86% |
| az 90-135 | 40 | 99.8 (99.5-100.0) | 92.5 (82.5-100.0) | 99.9 (99.7-100.0) | 95.0 (87.5-100.0) | 0.244 (0.220-0.258) | 18% | 60% |
| az 135-180 | 34 | 99.8 (99.6-100.0) | 91.2 (79.4-100.0) | 100.0 (99.9-100.0) | 97.1 (91.2-100.0) | 0.218 (0.209-0.229) | 12% | 91% |
| az 180-225 | 33 | 99.8 (99.6-100.0) | 87.9 (75.8-97.0) | 99.8 (99.6-100.0) | 87.9 (75.8-97.0) | 0.245 (0.160-0.264) | 30% | 58% |
| az 225-270 | 42 | 100.0 (99.9-100.0) | 97.6 (92.9-100.0) | 99.9 (99.8-100.0) | 95.2 (88.1-100.0) | 0.204 (0.127-0.221) | 33% | 88% |
| az 270-315 | 44 | 99.5 (99.0-99.9) | 84.1 (72.7-95.5) | 99.6 (99.2-99.9) | 86.4 (75.0-95.5) | 0.228 (0.195-0.241) | 23% | 84% |
| az 315-360 | 42 | 99.8 (99.6-100.0) | 88.1 (78.6-97.6) | 99.9 (99.7-100.0) | 90.5 (81.0-97.6) | 0.206 (0.153-0.224) | 29% | 90% |
| elev >= 45 | 67 | 99.8 (99.6-99.9) | 88.1 (80.6-95.5) | 99.9 (99.7-100.0) | 92.5 (86.5-98.5) | 0.144 (0.086-0.205) | 42% | 96% |
| elev >= 48 | 39 | 99.7 (99.5-99.9) | 84.6 (71.8-94.9) | 99.8 (99.7-100.0) | 89.7 (79.5-97.4) | 0.125 (0.077-0.192) | 44% | 95% |
| elev < 45 | 239 | 99.8 (99.7-99.9) | 91.2 (87.4-94.6) | 99.8 (99.7-99.9) | 92.5 (88.7-95.4) | 0.229 (0.223-0.234) | 19% | 74% |
| Black half (az 90-270) | 149 | 99.9 (99.8-99.9) | 92.6 (87.9-96.6) | 99.9 (99.8-100.0) | 94.0 (89.9-97.3) | 0.223 (0.213-0.232) | 23% | 74% |
| White half (az <90 or >=270) | 157 | 99.7 (99.6-99.9) | 88.5 (83.4-93.0) | 99.8 (99.7-99.9) | 91.1 (86.6-95.5) | 0.219 (0.211-0.229) | 24% | 83% |

Reading: trained only on 1,442 real photos, the pipeline reaches 99.8% per square and 90.5% all-64 boards with ground-truth corners, 92.5% with detected corners, against the earlier real-trained crop classifier (99.50% / 79.4%) and the synthetic-only v2 (93.0% / 0.3%). Per angle: the weak bins are low elevation (20-30 deg: 98.8% per square, 58% of boards, n=24) and the elevation 50-60 bin (74% of boards, n=19, CI wide); azimuth shows no clear pattern (all bins' CIs overlap, 84-98% boards). Board corners are the weak part: median max-corner error is 0.22 square and only 24% of photos are within 0.1 square (the synthetic-only BoardNet had 0.08 median on the same split), yet end-to-end accuracy with detected corners is not worse than with labelled corners because SquareNet tolerates ~0.25 square (trained with that jitter). Limits: one seed; bins with n<15 flagged; ChessReD2K has no photo above 72 deg and only 2% below 25 deg, so near-overhead and grazing views are untested by this table (the point of the next steps); one board and one piece set.

## 2026-11-14: Real-photo-only baselines on ChessReD2K, overall and per camera angle (DESIGN, written before any run)
Code: src/pieces/real/ (data_real.py, train_real.py, real_report.py, angles_*.py), src/pieces/eval_chessred.py · Data: ChessReD2K only, no render and no synthetic-pretrained weight: BoardNet and SquareNet start from ImageNet. Photos are the official game-disjoint split (train 1,442 / val 330 / test 306). Camera angles of every photo are estimated from its 4 labelled corners (src/pieces/real/angles_chessred.py; validated on exact rendered cameras: median elevation error 0.4-2.4 deg with 0.15-0.5% corner noise; ChessReD photos have no EXIF; ChessReD2K elevations are 15-72 deg, median 39, nothing near overhead).
Runs (all game-disjoint, definitions fixed now; recipe identical: lr 1e-3 AdamW + OneCycle, BoardNet 20 epochs batch 16, SquareNet 40 epochs batch 12, best epoch picked on the validation photos that satisfy the same filter as the training photos):
| Run | Train photos | Test photos (evaluated ONCE) |
|---|---|---|
| BASE | all train photos (1,442) | all test photos (306), reported overall and per angle bin |
| LAO-elev | train photos with elevation < 45 deg | test photos with elevation >= 45 deg (67; also >= 48 deg: 39) |
| LAO-az | train photos in the White half (az < 90 or >= 270) (712) | test photos in the Black half (149) |
Reported (each with photo count and 95% bootstrap CI over photos, 2,000 resamples): 13-class per-square accuracy, all-64 boards, board-corner error (max corner error in squares: median and share <= 0.1 / <= 0.25 square), with ground-truth corners (SquareNet only) and with BoardNet-detected corners (end to end; orientation of the a1 corner taken from the labels, as in earlier entries). Bins: elevation in 10 deg bins, azimuth in 45 deg bins; bins with < 15 photos are flagged.
Limits stated in advance: one seed per run; ChessReD2K shows one board and one piece set, so these are angle tests, not piece-set tests; ground-truth corner labels are the BoardNet targets, so corner error is relative to human labels; the 4 test games are the same 3 test games as the earlier synthetic entries.

## 2026-11-13: Result of the piece-source comparison (A0 procedural, A1 Staunton meshes, A2 TripoSR-from-photos)
Summary of the three arm entries above (ChessReD2K test, 306 boards, GT corners; detected-corner numbers are in each arm's entry; per-square 13-class accuracy / all-64 boards / wrong squares per board):
| Arm | per square | all-64 boards | wrong / board | K recall | K->B | P->B |
|---|---|---|---|---|---|---|
| A0 procedural | 93.8% | 2.3% | 3.96 | 52% | 112 | 180 |
| A1 Staunton meshes | 96.5% | 12.7% | 2.23 | 74% | 5 | 49 |
| A2 TripoSR from photos | 96.6% | 15.4% | 2.17 | 70% | 16 | 35 |
| Real-trained ResNet-18 (older entry, different pipeline) | 99.50% | 79.4% | 0.32 | | | |
Paired bootstrap on per-square accuracy: A1-A0 +2.71 (CI +2.38..+3.02), A2-A0 +2.81 (+2.50..+3.13), A2-A1 +0.10 (-0.17..+0.37); same with detected corners (+2.56, +2.55, -0.01).
Reading: real piece geometry (Staunton models or reconstructions from open photos) removes most of the K->B and P->B confusion that procedural pieces left, but the all-64 board rate is still 13-15% against 79% for the real-trained model, and K->Q (about 150 squares) is untouched by the piece source. ChessReD shows one Staunton-style set, so A1 partly matches the test set; A2 reaches the same level from photos, which supports "any pieces" for sets Staunton-like enough to be in the photo pool, but a second real test set with different pieces was not found, so wider generalisation is untested. Optional arm A3 (both pools) was not run. A0/A1/A2 each used 12 epochs (~75-90 min each on the shared GPU).

## 2026-11-13: Arm A2 (TripoSR meshes reconstructed from open-licence photos)
Train: `src/pieces/train_arms.sh A2` (12 epochs, ImageNet init, 4,803 procedural + 4,793 new renders whose pieces are the 30 gated TripoSR meshes) · Eval: `src/pieces/eval_chessred.py` once, then `src/pieces/arm_report.py` · Output: results/pieces/eval_A2/, results/pieces/arms.json

| ChessReD2K test, 306 boards (95% bootstrap CI) | 13-class per square | all-64 boards | wrong squares / board | K recall | Q recall | B recall | N recall | K->Q / K->B / P->B counts |
|---|---|---|---|---|---|---|---|---|
| gt corners | 96.6% (96.3-96.9) | 15.4% (11.4-19.3) | 2.17 (1.97-2.37) | 70.3% (66.2-74.3) | 72.2% (66.8-77.3) | 83.5% (80.2-86.5) | 80.0% (76.2-83.7) | 156 / 16 / 35 |
| det corners | 96.1% (95.6-96.5) | 14.1% (10.5-18.0) | 2.52 (2.26-2.79) | 68.6% (64.4-72.7) | 71.3% (66.1-76.4) | 81.7% (78.1-85.1) | 78.1% (74.1-82.1) | 157 / 19 / 33 |

Notes: image-to-3D from real photos works and helps as much as real Staunton models here: A2 - A0 = +2.81 points per square (paired bootstrap 95% CI +2.50..+3.13, GT corners), A2 - A1 = +0.10 (CI -0.17..+0.37): no detectable difference between A1 and A2. A2 has the best queen recall (72%) and fewest P->B errors (35), A1 the best king recall (74% vs 70%) and K->B (5 vs 16). K->Q stays at ~150 for all three arms. CAVEATS: (1) ChessReD2K shows one printed board and one black/cream Staunton-style set in all 20 games (checked: one image per game); the TripoSR pool contains Staunton-style plastic and wooden pieces (set A, Sheesham, plastic_big) that look like ChessReD's set, so this does not show transfer to very different pieces; (2) only 30 meshes (3 pawns) from 14 set ids, fewer than the 60 meshes / 10 sets aimed for; post-hoc, `plastic_staunton_N0` was seen to be a garbled knight the gate missed; (3) one seed per arm.

## 2026-11-13: Arm A1: real Staunton meshes (Poly Haven chess_set CC0 + Khronos ABeautifulGame CC BY 4.0)
Train: `src/pieces/train_arms.sh A1` (12 epochs, ImageNet init, 4,803 + ~4,800 renders; design in the entry below) · Eval: `src/pieces/eval_chessred.py` once, then `src/pieces/arm_report.py` · Output: results/pieces/eval_A1/, results/pieces/arms_partial.json

| ChessReD2K test, 306 boards (95% bootstrap CI) | 13-class per square | all-64 boards | wrong squares / board | K recall | Q recall | B recall | N recall | K->Q / K->B / P->B counts |
|---|---|---|---|---|---|---|---|---|
| gt corners | 96.5% (96.2-96.8) | 12.7% (8.8-16.7) | 2.23 (2.05-2.43) | 74.2% (70.6-77.8) | 65.9% (59.9-71.8) | 84.3% (81.3-87.1) | 83.6% (80.2-87.0) | 146 / 5 / 49 |
| det corners | 96.1% (95.7-96.4) | 11.4% (8.2-15.4) | 2.52 (2.29-2.75) | 74.0% (70.1-77.6) | 64.0% (58.4-69.8) | 84.2% (81.0-87.0) | 81.5% (77.9-85.1) | 143 / 6 / 57 |

Notes: same data, seeds, cameras and lights as A0; only the piece geometry differs. Big gains where the shapes are Staunton: K->B 112 -> 5, P->B 180 -> 49, K recall 52 -> 74%. K->Q is unchanged (146 vs 146). CAVEAT: ChessReD photographs one Staunton-style set, so a good part of this gain is A1 matching the test set; it does not by itself show generalisation to other pieces (see A2). 4,795 of 4,800 renders succeeded.

## 2026-11-13: Arm A0: control, procedural pieces only
Train: `src/pieces/train_arms.sh A0` (12 epochs, ImageNet init, 4,803 + ~4,800 renders; design in the entry below) · Eval: `src/pieces/eval_chessred.py` once, then `src/pieces/arm_report.py` · Output: results/pieces/eval_A0/, results/pieces/arms_partial.json

| ChessReD2K test, 306 boards (95% bootstrap CI) | 13-class per square | all-64 boards | wrong squares / board | K recall | Q recall | B recall | N recall | K->Q / K->B / P->B counts |
|---|---|---|---|---|---|---|---|---|
| gt corners | 93.8% (93.4-94.2) | 2.3% (0.7-4.2) | 3.96 (3.71-4.23) | 52.1% (48.0-56.4) | 52.7% (46.9-58.5) | 83.0% (79.8-86.2) | 75.4% (71.5-79.2) | 146 / 112 / 180 |
| det corners | 93.5% (93.0-94.0) | 2.3% (0.7-3.9) | 4.16 (3.86-4.46) | 52.6% (48.4-56.7) | 52.1% (46.5-57.4) | 81.3% (77.9-84.7) | 74.8% (70.7-78.8) | 137 / 114 / 152 |

Notes: v2 (same procedural pieces, 4.8k renders, v1-trunk init) had 93.0% / 0.3% on the same split; doubling the procedural data with ImageNet init gives 93.8% (CI 93.4-94.2). The K/Q problem is not a data-quantity problem (K recall 52%, Q 53%). Side rule `lum` (deployable). Renders: 4,796 of 4,800 ids succeeded (4 GPU-memory errors from other jobs on the shared GPU).

## 2026-11-13: Controlled comparison of piece sources: procedural vs Staunton meshes vs TripoSR meshes from real photos (DESIGN, written before any arm was trained)
Code: src/pieces/ (tripo_batch.py, normalise_meshes.py, extract_staunton.py, blender_render.py `--piece_source/--meshlib`, mesh_sheet*.py) · Question: does swapping the procedural pieces for (A1) real Staunton models or (A2) meshes reconstructed by TripoSR from open-licence photos fix the K/Q/B/P confusion that v2 showed on real ChessReD2K photos?

Arms (every arm = the same 4,803 procedural renders `part0-3` + 4,800 NEW renders; the new renders of all arms use the same ids 40000-44799, hence the same FENs, seeds, boards, colours, materials, cameras, lights and occluders; only the piece geometry source differs, enforced in code by a separate RNG stream for piece-source choices):
| Arm | New 4,800 renders use | Mesh pool |
|---|---|---|
| A0 | procedural pieces (control for "more data") | none |
| A1 | real Staunton meshes: Poly Haven `chess_set` (CC0) and Khronos ABeautifulGame (CC BY 4.0), 2 complete sets | 12 meshes |
| A2 | TripoSR meshes from open-licence photos (Wikimedia Commons), after a manual quality gate | 30 accepted of 48 generated; 14 set ids = about 11 physical sets/objects (2 complete), 6 photographers/institutions |
| A3 (optional) | 50/50 A1 and A2 pools | |
Per image one set is chosen; types the set lacks are filled from another set of the pool, and 15% of types come from a random other set. Library knights get a random yaw (their facing is unknown). Colours come from the renderer's own randomised materials: all mesh colours are dropped.
Training: `train_squares.py`, ImageNet init (NOT the v1 trunk that v2 used), same recipe and epochs for every arm; BoardNet fixed (results/pieces/board/board.pt). Hyper-parameters chosen on synthetic validation only (last 150 renders of each arm). Each arm is evaluated ONCE on the ChessReD2K test split (306 images), with ground-truth corners and with detected corners; metrics: 13-class per-square accuracy, boards all-64 right, mean wrong squares per board, recall of K/Q/B/N, counts of K->Q, K->B, P->B, bootstrap 95% CIs over boards (2,000 resamples).
Caveats fixed in advance: (1) ChessReD photographs one Staunton-style set, so A1 gaining partly means matching that set; A2 is the arm that tests "any pieces", but its pool is small (30 meshes, only 3 pawns) and lower quality than A1's; (2) no second per-square-labelled real test set with a different piece set and a usable licence was found, so the "any pieces" claim stays untested on a real set other than ChessReD's; (3) results are one training seed per arm.

## 2026-11-10: Piece recognition, v2 (wider crops, robust board fit), still zero-shot on ChessReD2K
Code: src/pieces/ (this commit) · Data: same 4,803 renders as v1 · Commands: `src/pieces/train_squares.py --epochs 12 --init <v1 trunk>` (canvas S=56, 2.7 squares headroom, ROI 2.4 up / 0.9 sideways), board net unchanged (v1), `src/pieces/eval_chessred.py` (3.9 min for 2,078 images), `src/pieces/bench.py` · Output: results/pieces/eval_v2/

Test split (3 games, 306 boards). v1 numbers in the entry below.

| | occupancy | piece type | 13 classes | boards all-64 right | wrong squares / board |
|---|---|---|---|---|---|
| Real-trained ResNet-18 baseline | 99.97% | | 99.50% | 79.4% | 0.32 |
| v1, GT corners | 99.46% | 92.17% | 92.14% | 0.0% | 5.03 |
| **v2, GT corners** | 99.57% | 93.05% | 93.02% | 0.3% | 4.46 |
| **v2, detected corners (end to end, orientation from labels)** | 99.02% | 92.62% | 92.58% | 0.3% | 4.75 |

All annotated photos (2,078): v2 GT corners 92.90% (13 cls), 99.55% occupancy; detected corners 91.98%, 98.61%.
Side rule (test, GT corners): lum 93.02%, oracle 93.02%, "nearer rank 1" 92.99%. Side wrong on 5 of 4,994 right-type squares.
Per-class recall (test, GT corners): empty .995, P .902, N .719, B .767, R .736, Q .593, K .482 (v1: Q .379, K .356). Main confusions: K->Q (195), K->B (79), P->B (205), Q->B (72).
Board detection, new corner-subset fit (all 2,078 / the 600-subset / test): within 0.1 sq 66.8% / 67.5% / 66.7%; within 0.25 sq 87.8% / 88.0% / 87.6%; within 0.5 sq 89.4% / 89.5% / 90.2%; gross errors (> 2 sq) 0.4% (v1 fit: 7.6%); median 0.08 sq. Classical detector, same 600: 65.3% (counts a 90 deg turn as failure).
Speed: 39 ms per board (detect + rectify + 64 squares, fp16, RTX 4060 Laptop, 1536 px input; image decoding excluded).

Notes:
- The headroom change fixed part of the K/Q problem (Q recall .38 -> .59, K .36 -> .48) but boards are still never all right: the remaining K/Q/B/P confusions are probably shape realism of the procedural pieces (untested). Synthetic validation type accuracy is 96.3% (v2, visible squares), so the remaining gap is mostly domain gap, not under-training.
- Crop geometry (headroom and side margin) was chosen from ChessReD2K TRAIN-split box statistics (`src/pieces/lean_stats.py`), never from the test split.
- Gross board failures came from picking two corner peaks next to each other; fixed by scoring 4-subsets with the lattice evidence. The rest are ~0.5-0.7 sq outward errors at the printed border line, which synthetic boards lack.
- Orientation (a1) is taken from the labels in every "corners" row, so 'end to end' means up to a 4-fold rotation of the board.

## 2026-11-09: Piece recognition trained only on synthetic renders, tested zero-shot on real ChessReD2K photos (v1)
Code: src/pieces/ @ commit "feat(pieces): Blender synthetic renderer ..." (canvas S=64 geometry) · Data: 4,803 Blender renders (`data/pieces/synth/part0-3`, seed 7, 16 samples + OptiX denoise, ~3 images/s with 4 processes), FENs from lichess 2013-01 PGNs, Poly Haven CC0 HDRIs/textures. NO real image used for training or tuning. Test: ChessReD2K (4TU, CC BY-NC-SA 4.0), official game-disjoint test split = 3 games / 306 images (same as the real-trained baselines), plus the 600-image board subset and all 2,078 annotated images · Commands: `blender -b -P src/pieces/blender_render.py -- ...`, `src/pieces/train_board.py --epochs 8`, `src/pieces/train_squares.py --epochs 10`, `src/pieces/eval_chessred.py` (2.7 min on the laptop for 2,078 images) · Output: results/pieces/eval_v1/

Per-square recognition, ground-truth corners and orientation (so it is comparable with the real-trained classifier), test split, 306 boards:

| Model | trained on | occupancy | piece type (7 classes) | 13 classes (type + side) | boards all-64 right | wrong squares / board |
|---|---|---|---|---|---|---|
| Real-trained ResNet-18 (RESULTS 13-class) | ChessReD2K train (real) | 99.97% | | 99.50% | 79.4% | 0.32 |
| **This: SquareNet v1, zero-shot** | synthetic only | 99.46% | 92.17% | 92.14% | **0.0%** | 5.03 |
| This, predicted corners (BoardNet) | synthetic only | 96.66% | 89.54% | 89.36% | 0.3% | 6.81 |

Sides with arbitrary colours: squares with the right type that got the wrong side = 7 / 4,848 (99.86% right) using 2-means on learned embeddings. Single-image rule "lighter cluster is White" gives the same 13-class number as the oracle assignment; the "cluster nearer rank 1" rule is 0.02 points lower.
Per-class recall of the type (test): empty .993, pawn .922, knight .651, bishop .778, rook .693, queen .379, king .356. Queens and kings are mostly called bishops (K->B 203, Q->B 135 of 3,000+).

Board detection (BoardNet, heatmaps + RANSAC lattice fit; success = max corner error <= 0.1 square, scored up to a 4-fold rotation, so it is MORE lenient than the baseline, which counted a 90 deg error as a failure):

| Subset | n | found | <= 0.1 sq | <= 0.25 sq | median error |
|---|---|---|---|---|---|
| 600-image subset used for the classical detector | 600 | 100% | 63.7% | 82.0% | 0.081 sq |
| test split | 306 | 100% | 64.1% | 83.3% | 0.082 sq |
| all annotated | 2,078 | 100% | 63.4% | 82.3% | 0.083 sq |
| classical detector (src/board), same 600 | 600 | | 65.3% (86.5% when it reports confidence) | | |

Notes:
- First finding: sides and occupancy transfer from synthetic to real; piece type does not yet (K/Q/B). Two causes found by looking at failures: (1) tall pieces lean far past the crop: on real train-split boxes the top of a piece sits 1.18 squares above its square centre (median), 2.0 (p90), 3.3 (p99), while v1 only gave 1.5 squares of headroom; (2) procedural K/Q/B shapes are probably still too unlike real Staunton sets (untested).
- Board failures: (a) 7.6% of images give a 7-8 square error because two nearby corner peaks were chosen (twisted quad); fixed in the v1b inference (see next entry). (b) the rest are ~0.5-0.7 square outward errors: ChessReD boards have a printed border line and coordinate letters, mine do not.
- The peak height `score` carries no information about correctness (0.83-0.88 everywhere), so it cannot be used as a confidence.
- The side/orientation rule needs the a1 corner, taken here from the labels. The real robot knows it from the fixed camera and the starting position.
- Occlusion ("covered by arm") is measured on synthetic validation only (99.4% head accuracy); no real image has an arm.
- Not run: image-to-3D (see survey), the robot camera, Kripner's frames.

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

## 2026-11-16: housekeeping note (disk)
To free disk during the stress tests I deleted regenerable data: data/pieces/synth_A0, synth_A1, synth_A2 (Blender renders of the synthetic arms, about 1.9 GB; `src/pieces/blender_render.py` regenerates them) and data/pieces/tripo/venv (the TripoSR virtualenv, about 5.8 GB, recreated by the setup in src/pieces/tripo). Nothing else was deleted.

## 2026-11-16: MULTISET dataset + ViT (user-approved plan "build the dataset and train the ViT"): PHASE A, frame fetch (design, written before the full run)
Sources: YunkerChess (HF PBatch23888/yunker-chess, CC BY-NC 4.0, 502+56+42 videos train/val/test, split by video) and ChessFlow (PBatch23888/chessflow, CC BY-NC 4.0, 100+13+13 videos); Fenit (all labelled photos, <= 1600 px); ChessReD2K (2,078 photos we have); ChessQ test-only. The datasets hold labels and boxes only; the frames come from YouTube videos of The Yunkers' Chess & Co and others, so the crops are for research in this course project only, kept under gitignored data/, never committed or redistributed.
Selection: ONE frame per position (video, game, ply), the middle one of the dataset's (up to 3) frames of that position (sorted by frame index): 22,014 + 2,527 + 1,775 Yunker and 6,112 + 797 + 863 ChessFlow = 34,088 crops. Crop = the dataset's board_box enlarged by 12% on every side (clipped to the video) so the corners are inside, with the part of overlay_box (the 2D answer board) inside the crop blacked out, exactly as the official script does (src/pieces/multiset/make_rows.py writes the filtered rows). Labels: the dataset FEN (the board in whatever orientation the camera shows it: the orientation is unknown, Phase B recovers it).
Fetch method pilot (5 random Yunker train videos, 53/52/23/29/... positions): (a) the official crop script run unchanged on the filtered rows vs (b) seek-based fetch (`yt-dlp -g` once per video, then one `ffmpeg -ss` per frame writing the crop). Measured: see the result entry below. Decision rule: the faster one with 0 failures and the same pixels policy; then shard by video (4-5 parallel CPU jobs through dibs, resumable, two passes so failures are retried once), budget 6 GB for crops, stop below 8 GB free.

### Phase A pilot result (5 random Yunker train videos: piiLdknKChA, vNs6-6-H4DM, F14j9xfXJTI, rtVnAMMECwE, iW06IuquIt4)
| method | frames | wall / CPU | disk | failures |
|---|---|---|---|---|
| (a) official script, unchanged, all 3 frames per position (591 frames) | 591 | 85 s wall for the 5 videos (17 s per video, 68 s user CPU, 134 MB RAM) | 30 MB of crops; each video deleted after cropping (peak = one video) | 0; the script's crop_hash check passed on every video |
| (b) seek: `yt-dlp -g` + one `ffmpeg -ss` per frame (middle frame per position, with margin) | 202 | 545 s of worker time with 2 workers (2.7 s per frame per worker) | 8.8 MB | 0 |
Extrapolated to the 34,088 crops: (a) about 17 s per video x 726 videos = 3.4 h in one process (the cost is the video download, independent of how many frames are taken), (b) about 25 h per worker. Decision: (a), the official script unchanged, run on the filtered rows (make_rows.py), 5 parallel dibs CPU jobs (4 Yunker train shards + 1 job for ChessFlow and the val/test splits), resumable, two passes. Under the load of this shared machine each video takes about 75 s, so the full fetch takes about 2.5 h. The crop_hash check warns on every video because the boxes were enlarged by the 12% margin (the hash is of the original region); the original-box pilot passed it. Whether a downloaded encoding fits the dataset's frame timing is checked indirectly in Phase B (an occupancy reading that disagrees with the FEN rejects the frame).

## 2026-11-16: MULTISET PHASE B: well-defined labels (design, written before the labelling run)
Goal: for every fetched frame, verified corners + orientation + 64 square labels with no human in the loop and a measured error rate. Procedure (src/pieces/multiset/label_frames.py): (1) BoardNet (round 0 = the ChessReD-only BASE BoardNet; later rounds the self-trained one) is run on the crop letterboxed at zoom 1.0 and its horizontal flip (stage 1; zooms 0.75, 1.4, 1.9 added as stage 2 for frames that fail); every candidate board is refined by the lattice fit (sub-pixel X-corners + RANSAC homography, kept only with >= 25 inliers, RMS <= 0.06 square, convex sane quad) and duplicates are dropped. (2) Each refined candidate is rectified and the ViT-S fine-tuned of T2 (ChessReD-trained only) reads the 64 squares; only OCCUPANCY (empty vs piece) is used, which generalised at >= 99% on unseen sets (Fenit) and so can validate a label it did not see. (3) The dataset FEN's occupancy is compared with that reading under the 4 rotations of the board (the FEN is in the camera's orientation, so a1 is unknown); no mirror is tried. (4) ACCEPT iff best agreement >= 62 of 64 squares and the second-best rotation of the winning candidate is >= 6 squares worse, with the refinement residual below the thresholds in (1). An accepted frame stores corners (a1,h1,h8,a8 in crop px) and the 64 labels from the FEN. (5) Self-training: BoardNet is retrained on ChessReD train (x2) + a video-balanced sample of the ACCEPTED TRAIN-split frames (never val/test splits, ChessQ or Fenit), with scale augmentation that also zooms out (tight crops), corner/lens/roll augmentation as before; the rejected frames are re-run with the new BoardNet; 1-2 rounds. QA: acceptance rate per source and round; contact sheets of >= 100 random accepted frames from many videos with grid and labels drawn on, checked by eye to estimate the label error rate (reported with a binomial CI); a sheet of rejected frames with the reason (no candidate, low agreement, ambiguous rotation). Known failure modes to look for: a position whose occupancy is rotationally symmetric (the margin rule rejects it), a frame that shows a different position than the FEN (a late 2D board; the agreement test rejects it), a lattice shifted by one rank that still matches the occupancy (not detectable by occupancy: checked in the sheets).

## 2026-11-16: MULTISET PHASE C/D designs (written before the training / evaluation runs)
**Phase C (classifier).** Model: DINOv2 ViT-S/14 fine-tuned (backbone lr 0.05x head, as T2) with UPRIGHT crops (crop_models `dinos-ft-upright`; the pose uses the focal length estimated from the validated corners with fallback max(W,H)). Training data: ChessReD2K train (1,442 photos, GT corners) + accepted YunkerChess-train + ChessFlow-train frames (validated corners and labels, all accepted frames, one per position); validation: ChessReD val (330) + accepted val-split frames of both sources. Hold-outs, never trained on: accepted YunkerChess/ChessFlow TEST-split frames (by video), ChessReD test (306; per elevation bin), ChessQ test (50 photos: fully automatic with the new BoardNet + refinement + automatic orientation rule, and with the 18 precise verified corners), Fenit (all labelled photos, as a new set and overhead views). Baselines scored with the same evaluators: BASE SquareNet, the T2 ChessReD-only ViT-S (headroom crop) and the T3 ChessReD-only upright ResNet-18. Optional ablations if time allows: + Fenit in training (reported separately), ViT-B/14 (only if it fits in VRAM through dibs, batch 1-2 boards). One seed; epochs set by the run time available (batch 2 boards = 128 crops; the T2 fine-tuned ViT-S took 6 epochs of 1,442 photos).
**Phase D (evaluation).** For every test set: squares %, exact boards %, mean wrong squares, per-class recall, per set/video (mean and minimum over videos) and per elevation bin (elevation estimated from the corners where the angle is not known), each with bootstrap CIs over frames. ChessQ: compared with the published benchmark/metrics.json. Corners: detector error and failure rate on ChessQ, Fenit and the held-out video frames before and after BoardNet self-training (error = max corner error in squares against the validated/verified corners; failure = no candidate or error > 0.5 square).
Caveat to keep in mind: the held-out video frames can only be scored where the labelling procedure accepted them (corners + labels validated by the occupancy agreement), so that score is on an easier subset than all frames; the acceptance rate on the test split is reported next to it.

### Phase B round 0 result and BoardNet self-training round 1 (design before the run)
Round 0 (BASE BoardNet = ChessReD only, lattice refinement, T2 ViT-S occupancy validator, accept: >= 62/64 agreement and >= 6 squares margin over the second rotation) on the fetched frames: YunkerChess train 22,014 frames -> 9,500 accepted (43.2%; 381 of 502 videos have at least one accepted frame; rejected: no refined candidate 4,747, low agreement 7,719, ambiguous rotation 48); ChessFlow train 4,180 fetched frames -> 586 accepted (14.0%, 30 of 67 videos; ChessFlow is broadcast footage with very low, wide camera views where BASE finds no board in half the frames); ChessFlow val 62/797 (7.8%) and test 104/863 (12.1%).
Round 1 BoardNet: starts from the BASE BoardNet weights, trained on ChessReD2K train (repeated x2) + the accepted TRAIN-split frames of round 0, at most 15 per video (4,801 frames, 411 videos; video diversity over near-duplicates), 10 epochs, lr 3e-4, batch 12; augmentation as before (scale, shift, roll, lens distortion, photometric) with an extra zoom-out range for the tight video crops (log-scale -0.9..0.2); validation = ChessReD val heatmap loss. Never trained on val/test splits, ChessQ or Fenit. Then round 1 re-labelling of the frames REJECTED in round 0 (train, plus val/test for the held-out evaluation sets), accept rule unchanged.

### Phase B round 1 result and BoardNet round 2 (design before the run)
BoardNet round 1 (init BASE, ChessReD x2 + 4,801 accepted frames from 411 videos, 10 epochs): ChessReD val heatmap loss 0.726 (BASE) -> 0.388; ChessReD2K detector error unchanged in kind (median max-corner error 0.226 -> 0.220 square, within 0.25: 73.4% -> 78.1%); ChessQ fully automatic candidates 31 -> 46 of 50 (by eye on overlays: correct on 30, up from 18; 16 candidates wrong, 4 none). Relabelling of the round-0 REJECTED frames with board_r1: YunkerChess train 12,514 -> 6,247 accepted (49.9%); ChessFlow train 3,594 -> 2,290 (63.7%), val 735 -> 412, test 759 -> 453. Cumulative (r0+r1): YunkerChess train 15,747 of 22,014 (71.5%, 494 of 502 videos), ChessFlow train 2,876 of 4,180 fetched frames (68.8%), val 59.5%, test 64.5%.
BoardNet round 2: init board_r1, trained on ChessReD x2 + accepted frames of r0+r1 (<= 20 per video), 8 epochs, lr 2e-4, final-epoch weights used (save_last: selection by ChessReD val alone can pick an under-adapted epoch); then the frames still rejected after r1 are re-run with board_r2 (round 2, the last round) and the held-out val/test frames are labelled with the final BoardNet.

### Phase C run design (before the run)
Classifier `dinos-ft-upright` (DINOv2 ViT-S/14 fine-tuned, backbone lr 0.05x head, upright crops), batch 2 boards (128 crops), lr 1e-3 (head), AdamW + OneCycle, 4 epochs over: ChessReD2K train 1,442 photos (GT corners) + 11,625 accepted YunkerChess/ChessFlow train frames (<= 24 per video; 10,243 Yunker from 502 videos' accepted frames, 1,382 ChessFlow from 61 videos; validated corners and labels from rounds r0+r1; the frames accepted only in round 2 are not used), per frame the focal length estimated from its validated corners (fallback max side). Monitoring: ChessReD val 330 + 115 accepted ChessFlow val frames (checkpoint = best val). Epoch count is limited by the time budget (about 24 min per epoch). One seed. Hold-outs are scored afterwards with the same evaluators as the baselines.

### Phase B QA (accepted frames, rounds r0+r1): label error estimate
Method: 120 accepted frames drawn at random, one per video (120 different videos, both sources), drawn with the oriented 8x8 grid and the 64 FEN letters (src/pieces/multiset/qa_sheet.py; sheets data/pieces/multiset/qa/cum_acc_*.jpg, not committed: they contain video frames) and checked by eye for (a) grid on the squares with a1 in the right place, (b) letters on the right pieces. Result: 116 of 120 clean; 4 doubtful on the grid (EM_hBVNOet4, cMg1nk8qTDY, _MxMJRKiGbc, 6uKaNIAuye8: the grid looks narrower or shifted against a partly cropped or strongly tilted board; all four still had >= 62/64 occupancy agreement, so their LABELS are probably right even if the corners are off by a fraction of a square). Estimated corner-doubt rate 3.3% (binomial 95% CI 1.3-8.3%), estimated label error rate <= 3.3% (upper bound: a doubtful grid with 62+ agreeing squares almost always still names the right pieces). Not detectable by this check: a lattice shifted by a whole rank or file on a sparse position (no such case seen), a position label that is wrong for the frame but happens to agree on >= 62 squares (the dataset's own agreement filter makes this rare). The QA sees only accepted frames; a sheet of rejected frames shows the reasons (data/pieces/multiset/qa/pilot_rej_0.jpg, cf_rej_0.jpg): ChessFlow broadcast views with a very low camera where BASE found no board, partial boards, hands over the board.

### Phase C result: training (ViT-S/14 fine-tuned, upright crops)
`dinos-ft-upright`, 4 epochs (about 24-32 min each), 11,625 accepted video frames (YunkerChess train 10,243 from 502 videos, ChessFlow train 1,382 from 61) + 1,442 ChessReD2K train photos; validation (ChessReD val 330 + 115 ChessFlow val frames) per-square 13-class accuracy 94.6 / 97.5 / 99.1 / 99.4% after epochs 1-4 (best = epoch 4). Checkpoint results/pieces/multiset/cls/vits_upright/squares.pt (not committed). Phase D numbers follow below once the dibs evaluation has run.
Held-out data actually available (YouTube blocked further fetching around 03:00 and again later; no cookies/login used): YunkerChess test 1,712 of 1,775 frames (41 of 42 videos), ChessFlow test 863 of 863 and val 797 of 797, YunkerChess val 0 of 2,527 (never fetched), ChessFlow train 5,559 of 6,112. Total fetched 31,945 of 34,088 positions (93.7%).

## 2026-11-16: MULTISET PHASE D RESULTS (new multiset ViT-S upright vs the old models; designs above)
Models: NEW = DINOv2 ViT-S/14 fine-tuned, upright crops, ChessReD train + 11,625 validated video frames (4 epochs); BASE = whole-board SquareNet (ChessReD only); T2 = ChessReD-only ViT-S (headroom crop); T3 = ChessReD-only ResNet-18 upright. All squares are scored with the same decoder (13 classes, side rule `lum`), bootstrap 95% CI over frames/photos in brackets, one seed each. Scripts: src/pieces/multiset/{eval_items,eval_models.sh,paired_new,corner_eval}.py, src/pieces/real/stress/{chessq_score,fenit_score}.py.
| test set | n | BASE | T2 ViT-S (ChessReD only) | NEW multiset ViT-S upright | paired NEW - T2 |
|---|---|---|---|---|---|
| held-out video frames, accepted (YunkerChess test 1,329 + ChessFlow test 577; 51 videos): squares / exact | 1,906 | 83.3 / 0.2% | 89.9 / 1.4% | **99.1 (99.0-99.2) / 62.5%** (mean wrong 0.58 squares) | +9.2 (8.9, 9.4) / +61.1 (58.8, 63.3) points |
| of which YunkerChess / ChessFlow | 1,329 / 577 | | | 99.2 / 66.8% ; 98.8 / 52.5% | |
| ChessReD2K test, GT corners: squares / exact | 306 | 99.8 / 90.5% | 99.8 / 92.5% | 99.7 / 88.6% (84.6-91.8) | -0.13 (-0.22,-0.04) / -3.9 (-7.5,-0.3) |
| ChessQ, fully automatic (round-2 BoardNet + refinement + automatic orientation rule): squares / exact boards | 50 | 41.5 / 0 | 47.7 / 0 (base corners); 79.6 / 2 (r2 corners) | **87.2 (81.0-92.6) / 10 (20%)**, mean wrong 8.2 | +7.6 (4.9,10.8) / +16 pts (6,28) (same corners) |
| ChessQ, eye-verified corners (30 photos): squares / exact | 30 | 76.7 / 0 | 85.2 / 0 | **93.9 (91.1-96.4) / 6 (20%)** | +8.8 (5.2,12.8) / +20 pts (6.7,36.7) |
| Fenit, GT corners (299 photos): squares / exact | 299 | 92.5 / 4% | 94.3 / 13% | **95.3 (94.7-96.0) / 27% (81)** | +1.0 (0.6,1.5) / +14.1 pts (8.7,19.1) |
Published ChessQ (benchmark/metrics.json, fully automatic, all 50 photos): paper_small 72.5% / 6%, paper_large 83.4% / 18% (mean wrong 10.6), v4_lite 94.9% / 30% (3.2), v5_lite 96.7% / 36%, v4_large 96.8% / 52%. Our fully automatic result (87.2% squares, 20% exact, mean wrong 8.2) is above paper_large and below v4_lite.
**Per set / video / angle / class.** ChessQ verified-30, by set (squares %, n): chessbar 99.4 (5), google-green 96.9 (2), google-brown 97.7 (2), susu 97.2 (5), wooden 94.8 (3), gab 94.1 (5), ber-tiny 90.0 (5), oleg 70.3 (2), google-blue 100 (1); markers present 97.1 (20) vs absent 87.5 (10). The carved sets that were unscoreable in T1 (gab 94.1%) are now read well once their corners are precise. Held-out videos: per-video mean 99.0% squares (51 videos; worst video 90.6%), 62.1% exact boards per video on average; by elevation (estimated from the corners): 0-30 deg 99.4% / 71.4% exact (175 frames), 30-45 99.0 / 61.7 (1,259), 45-65 99.2 / 61.4 (471), 65-91 only 1 frame. Per-class recall, held-out videos: empty 99.8, P 97.6, N 98.2, B 97.5, R 97.8, Q 95.2, K 96.1, p 99.1, n 99.0, b 97.8, r 98.5, q 94.8, k 94.3; Fenit (new vs ChessReD-only T2): P 82 (89), N 57 (52), B 85 (77), R 86 (80), Q 22 (12), K 73 (71), p 90 (92), n 70 (56), b 78 (53), r 85 (73), q 26 (20), k 67 (53). Fenit by elevation (new): 0-45 deg 95.9% squares / 36% exact (174 photos), 45-65 95.3 / 20 (88), 65-91 overhead 92.4 / 3 (37); piece type among colour-right 90.8 / 84.6 / 67.9%. ChessReD2K test by elevation (exact, new): 20-30 deg 66.7 (24), 30-40 96.7 (122), 40-50 90.0 (140), 50-60 57.9 (19).
**Regressions and limits (stated, not hidden).** (1) In-distribution ChessReD exact boards dropped slightly (88.6% vs 92.5% T2, paired -3.9, CI -7.5 to -0.3; squares -0.13): the mixed training diluted ChessReD's weight (4 epochs) and the model never saw a ChessReD-only schedule; not a collapse, but not an improvement. (2) Colour (white vs black) on Fenit fell from 98.5% (T2) to 91.8%: the oracle cluster assignment gives 91.9%, so the loss is in the colour embedding clustering, not the lum rule (the `start` rule is worse, 86.0%); Fenit's brown/cream wooden set is not in the video data. (3) Overhead (65-91 deg) remains the weak case: 3% exact boards on Fenit; the video data has almost no such views (1 held-out frame). (4) The held-out video numbers are on the frames the validation accepted (YunkerChess test 77.6% of its frames, ChessFlow test 66.9%): a selected, easier subset; the labels were validated with the ChessReD-only ViT occupancy reading, so occupancy errors that the T2 model shares are invisible to the filter. (5) YunkerChess test lacks 63 frames (one video unavailable), YunkerChess val was never fetched; ViT-B/14 and the LAO tests were not run (the new model trains on all angles; LAO numbers exist only for the ChessReD-only models, see T2). (6) ChessQ eye-verified set: 12 of its 30 photos were selected from round-1 detector output, so the corner comparison on it is not independent for the later BoardNets; the classifier comparison on it (same corners for every model) is fair. (7) One seed per model; deltas below about 1 point of exact boards on 300 photos are noise.
**Corners before/after (fully automatic detector = multi-scale BoardNet + lattice refinement).** Fenit 299 photos: failure rate (no board or error > 0.5 square) 13.7% (BASE) -> 3.7% (round 1) -> 2.7% (round 2); within 0.25 square 85.0 -> 91.6 -> 92.0%; median error where found 0.138 -> 0.137 -> 0.137 square (precision is set by the refinement, not by the detector); failures by elevation (0-45 / 45-65 / 65-91 deg): BASE 19.0 / 8.0 / 2.7%, round 1 5.7 / 1.1 / 0.0%, round 2 4.0 / 1.1 / 0.0% (results/pieces/multiset/corners_*.json). ChessQ 50 photos with a correct automatic board by eye: 18 (BASE) -> 30 (round 1; candidates on 46 of 50) -> 29 of the 30 eye-verified photos reproduced by round 2 (candidates on 48 of 50). ChessReD2K detector error: median 0.226 -> 0.220 square, within 0.25: 73.4 -> 78.1% (round 1). Held-out videos: acceptance of the labelling procedure on the test splits 12% -> 67% (ChessFlow) and 78% (YunkerChess test, first labelled with round 2).

## 2026-11-16: OVERHEAD (issue #13): can the multiset pipeline READ THE MOVE from the robot's overhead camera? PART 1 (design, written before scoring)
Data: Kripner's real SO-101 king-move episodes (HF Kripi/so101-chess-king-moves-real, Apache-2.0; overhead AV1 video only, local under data/kripner_real, gitignored): 261 teleop episodes, one king moving source -> target on an otherwise empty board; 259 used (all `good` outcomes except episode 94, which has no stage marks; episode 20 is `drop`). Per episode: first frame, last frame, 3 mid frames, and the median of 21 frames (arm removed). The camera is about 24 deg from vertical (about 66 deg elevation), the regime where the model is weakest (Fenit overhead: 3% exact boards).
Corners: undistort with results/kripner_calib/overhead.json (K/dist/newK, rms 0.53 px), then the fully automatic detector = multi-scale round-2 BoardNet + lattice refinement, run on (a) the per-episode median and (b) each frame; (c) the median corners shared by the first and last frame of an episode. Orientation: fixed-camera prior (A1_HINT = (1280,0) in the raw view, mapped through the undistortion; the hint picks which detected corner is a1, a global handedness is fixed once by which of the two windings puts the king on its known square more often), NOT the automatic orientation rule (a lone king cannot orient a board and the robot will have this prior). Corner success: per-frame corners vs the episode median (max corner distance in squares), and a QA contact sheet of at least 40 episodes (grid + a1 marker) checked by eye; reported as the % of episodes with a correct grid.
Classifiers on the SAME corners: new multiset ViT-S (upright crops, focal length from the corners as in training), ChessReD-only ViT-S (T2, headroom crop), BASE SquareNet. Frames: first and last of all 259 successes, and the old 44-episode subset (every 6th episode) for a direct comparison with the 2026-11-06 baseline (ChessReD-only occupancy CNN: files a-f most-occupied = king's square 78.0%, king's square called occupied 52.5%, 0.08 false-occupied squares per frame; files g-h under the parked arm 37.9%).
Metrics (king on files a-f and g-h separately, as in the baseline): king's square called occupied (p(piece) > 0.5); most-occupied square = king's square; false-occupied squares per frame (a-f squares other than the king's; all squares also reported); king type recall and colour (lum head > 0.5 = white; the colour of the lone king is read from the image, not assumed). MOVE DETECTION from the first vs last frame, two variants: (a) known source (the robot knows where the king was): target = the most-occupied square other than the source in the last frame, and the source must read empty in the last frame; (b) no prior: source = the square whose occupancy fell most, target = the square whose occupancy rose most. Exact-move rate with Wilson 95% CIs. Mid-episode frames (arm in view) are scored for king-square occupancy only. One seed, no training on Kripner frames.

### OVERHEAD Part 1 results (Kripner real frames, 259 successful episodes; first + last frame of each = 518 frames; scripts src/pieces/overhead/*, numbers results/pieces/overhead/king_eval.json, king_extras.json)
**Corners.** Round-2 BoardNet + lattice refinement found a board in all 777 images (259 medians + 518 first/last frames). Per-episode median image (arm removed): grid correct on **56 of 60** randomly drawn episodes by eye (93.3%; failures ep 18, 24, 36, 91: sub-lattice fits), a1 top-right (fixed-camera prior) in all 60; automatic proxy on all 259: 95.0% of the median grids within 0.25 square of the fixed-camera consensus grid (the elementwise median over episodes of the oriented median-image corners; a1 pixel std 2.5 / 1.2 px, so the camera barely moves). **Per-frame detection on the first/last frames (arm parked over the left files): only 27% agree with the median grid within 0.25 square** (median disagreement 1.05 square; sub-lattices next to the arm). Three corner sources are scored: the episode median, the frame's own detection, and the consensus grid (a fixed-camera calibration, derived from detector outputs without labels, which the robot will have).
**King check and move detection (all 259 episodes; king on files a-f: 363 frames; g-h: 155 frames; Wilson 95% CIs).**
| classifier, corners | a-f: king's square occupied | a-f: most-occupied = king | g-h (arm): occupied | MOVE (a) known source | MOVE (b) no prior | both squares on a-f: (a) / (b) |
|---|---|---|---|---|---|---|
| NEW multiset ViT-S, consensus grid | 99.4% (98-100) | 98.6% (97-99) | 51.0% (43-59) | 79.5% (74-84) | 71.4% (66-77) | 99.2% (126/127) / 99.2% |
| NEW multiset ViT-S, median grid | 96.4% (94-98) | 94.5% (92-96) | 47.7% | 75.7% (70-81) | 68.7% (63-74) | 95.3% / 96.1% |
| NEW multiset ViT-S, per-frame grid | 76.6% (72-81) | 61.2% (56-66) | 29.0% | 50.2% (44-56) | 27.8% (23-34) | 57.5% / 40.2% |
| ChessReD-only ViT-S (T2), consensus | 94.2% (91-96) | 90.9% (88-93) | 53.5% | 79.9% (75-84) | 67.2% (61-73) | 100% (127/127) / 90.6% |
| BASE SquareNet, consensus | 87.3% (84-90) | 39.4% (35-45) | 52.3% | 37.1% (31-43) | 61.4% (55-67) | 52.8% / 81.9% |
False-occupied squares per frame on files a-f: 0.025 (multiset, consensus), 0.022 (T2), 0.052 (BASE); over all squares 1.2 / 2.3 / 3.3 (the arm). Mid-episode frames (arm in view, king in the gripper; 777 frames): mean number of squares called occupied 4.4 (multiset), 6.2 (T2), 8.7 (BASE) (the true board has at most the king).
Move detection by region (multiset, consensus grid; exact (a) / (b)): source and target both on a-f 126/127 (99.2%) / 126/127 (99.2%); source g-h, target a-f 49/55 (89.1%) / 27/55 (49.1%); source a-f, target g-h 23/54 (42.6%) / 26/54 (48.1%); both g-h 8/23 / 6/23. Every miss involves files g-h, where the recordings park the arm at the start/end of episodes.
**Piece type from overhead (what the lone king is called, a-f frames, consensus grid).** NEW multiset: K 21 / B 224 / R 40 / Q 29 / P 36 / N 11 / empty 2 of 363: king type recall **5.8%** (calls it a bishop 62%), white 99.4%. ChessReD-only ViT-S: K 267 (73.6%; type recall 78.0%), Q 50, B 12; white 90.4%. BASE: K 33%, Q 28%; white only 29%. So the video-trained model reads occupancy from above better (99.4% vs 94.2%) but lost the piece-type ability (video data has no overhead views; matches Fenit overhead: 3% exact boards).
**Old 44-episode subset** (every 6th episode, a-f frames n=59): multiset, consensus grid: most-occupied = king 98.3% (58/59; CI 91-100), king's square occupied 100% (59/59), false-occupied 0.034 per frame, move (a) 33/44 = 75.0% (CI 61-85); median grid 89.8% / 93.2% / 0.051 / 70.5%. 2026-11-06 baseline (ChessReD-only occupancy CNN, per-episode median grid): 78.0% / 52.5% / 0.08.
Reading and limits: occupancy-based move reading from the overhead camera is essentially solved when both squares are clear of the arm (99.2%, no prior needed) and is limited by the parked arm on g-h in these recordings; piece TYPE from overhead is not usable with the multiset model (6% king). Camera: one fixed camera and one board; the consensus grid is session-specific (a fixed-camera calibration, not a general detector); per-frame detection with the arm in view fails; 'king white' assumed from the contact sheets; the three mid-episode frames per episode are only scored for false-occupied squares; no Kripner frame was used in training. Single seed per classifier.

## 2026-11-16: RULES LAYER (issue #7, "read the human's move"): PART 2 design (written before scoring)
Prototype: from the KNOWN position at t (FEN placement of a held-out YunkerChess/ChessFlow test frame; side to move from the ply parity; castling rights where king and rook stand on their home squares; en passant captures allowed for any pawn that could have just been double-pushed; chess960-aware python-chess 1.11.2) enumerate every legal move, build the resulting position and score it by the log-likelihood of the frame at t+1 under the 13-class square probabilities; take the argmax. 13-class probabilities from the multiset ViT-S (upright): [P(empty), P(type k) x P(white), P(type k) x P(black)], temperature T on the type probabilities and a logistic slope on the lum head for P(white), both fitted on TRAIN-split videos only (40 YunkerChess + 15 ChessFlow train videos, all their consecutive single-ply pairs): the pair of values maximising top-1 move accuracy there. Corners: FULLY AUTOMATIC (round-2 BoardNet + lattice refinement, most inliers) per frame, no orientation prior: the rotation (which corner is a1) of frame t comes from its own known position (occupancy agreement), frame t+1's from corner alignment with frame t (variant: free = best over 4 rotations). Pairs = consecutive fetched positions of one game (one frame per position, the middle one); ply gap 1 = a single move (the task); gap >= 2 = a jump (missing positions, i.e. real non-single-ply jumps; takebacks: the one takeback game of the test set is not separable in the positions). Evaluated on ALL fetched test frames (frames where no board is found count as failures) and on the subset of pairs where both frames passed the label validation. Reported next to top-1 move accuracy: exact-board accuracy of the unconstrained per-square argmax at t+1. 'Unexplained change' flag: gap = log-likelihood of the unconstrained per-square argmax minus that of the best legal move; flagged when the gap exceeds the 0.90 / 0.95 / 0.99 quantile of the gap on true train moves (false-alarm rate on true moves measured on the test pairs; hit rate on the jump pairs; share of wrongly read single moves that get flagged). One seed.

## 2026-11-16: OPTIONAL RETRAIN: ChessReD up-weighted x3 (design before the run)
Question: is the -3.9 point ChessReD exact-board drop of the multiset ViT-S just ChessReD being under-weighted? Same recipe as `cls/vits_upright` (DINOv2 ViT-S/14 fine-tuned, upright crops, 4 epochs, batch 2 boards, lr 1e-3, same 11,625 accepted video frames + same validation), except ChessReD2K train photos are repeated 3x per epoch (4,326 + 11,625 samples per epoch, about 33 min per epoch). Then re-scored on every set with the same evaluators (src/pieces/multiset/eval_models.sh) and compared with the original multiset model by paired bootstrap. Output results/pieces/multiset/cls/vits_upright_cr3. One seed: differences below about 1-2 points of exact boards on 306 photos are noise.

### PART 2 results: legal-move reader on held-out test videos (fully automatic corners; fit on train videos: T = 1.5, colour slope 4, train top-1 86.5% on 1,465 pairs; src/pieces/rules/*, results/pieces/rules/rules_eval.json)
| test pairs (single ply) | n pairs | frames without a board | top-1 move accuracy (95% CI) | exact board at t+1, unconstrained per-square argmax | true move in the legal set |
|---|---|---|---|---|---|
| YunkerChess test, all fetched frames | 1041 | 75 (counted as failures) | **84.0% (82-86)** | 50.6% (48-54) | 966/966 |
| YunkerChess test, both frames validator-accepted | 749 | 0 (counted as failures) | **93.1% (91-95)** | 62.1% (59-65) | 749/749 |
| ChessFlow test, all fetched frames | 645 | 136 (counted as failures) | **68.1% (64-72)** | 25.0% (22-28) | 506/509 |
| ChessFlow test, both frames validator-accepted | 373 | 9 (counted as failures) | **90.1% (87-93)** | 38.3% (34-43) | 361/364 |
| YunkerChess test, all, free rotation of t+1 | 1041 | 75 (counted as failures) | **85.8% (84-88)** | 51.7% (49-55) | 966/966 |
| ChessFlow test, all, free rotation of t+1 | 645 | 136 (counted as failures) | **69.6% (66-73)** | 25.6% (22-29) | 506/509 |
Reading: the legal-move constraint turns a 51% exact-board reader into an 84% move reader on YunkerChess test (all fetched frames, fully automatic corners) and 93% on the validated subset; on ChessFlow's low broadcast views 25% -> 68% (90% on the validated subset). The 'true move in legal set' check shows the move generator covers castling, en passant and promotion for 100% (Yunker) and 99.4% (ChessFlow) of true moves. Free rotation of the t+1 frame adds 1.5-2 points (alignment with frame t is slightly worse than choosing the best of 4).
**Unexplained-change flag.** Two statistics, thresholds from true moves of the TRAIN videos. (1) likelihood gap = LL(unconstrained per-square argmax) - LL(best legal move), flagged above the 0.90 / 0.95 / 0.99 train quantile (41.9 / 71.7 / 194.7): on YunkerChess test, false alarms on true single moves 79/966 (8.2%) / 43/966 (4.5%) / 11/966 (1.1%), hits on real non-single-ply jumps (consecutive fetched positions 2 or more plies apart, 587 pairs) 104 (17.7%) / 33 (5.6%) / 4 (0.7%); ChessFlow 67/509 -> 32/176, 49/509 -> 14/176, 6/509 -> 3/176. The gap barely separates jumps from true moves because misread squares (confident wrong classes) make the gap large on true moves too. (2) occupancy disagreement = number of squares where the frame's occupancy (P(empty) < 0.5) differs from the best legal move's position, threshold >= 4 squares (smallest value with <= 5% false alarms on train; 30.6% / 22.7% / 18.8% of train true moves have >= 1 / 2 / 3 disagreeing squares because of hands over the board): YunkerChess test false alarm 117/966 (12.1%; the threshold calibrated on 55 train videos transfers badly: test frames are harder), hit on jumps 269/587 (45.8%); ChessFlow 83/509 (16.3%), 74/176 (42.0%). Conclusion: the flag is a weak detector in this prototype; the occupancy statistic is better than the likelihood gap (46% hits at 12% false alarms) but far from reliable. Limits: one frame per position (consecutive plies only when both positions stood still, so test pairs are the easier moves), no takeback pair is identified, frames without a board are failures, positions known exactly at t (no error propagation), orientation of frame t from the known position, one seed, thresholds fitted on 55 train videos.

## 2026-11-16: CONFOUND CHECK (part 3B): is the overhead king -> bishop collapse the crop or the data? (design before scoring)
Facts: the ChessReD-only ViT-S of T2 (`dinos-ft-current`) uses the plain headroom crop; the multiset ViT-S uses UPRIGHT crops, so the two models differ in data AND crop geometry. Existing models only, no training: (1) Kripner king type/colour/moves with the ChessReD-only ResNet-18 UPRIGHT (T3), with BASE (already scored), and with the multiset weights run with the PLAIN headroom crop at test time (a domain shift: the weights were trained with upright crops, but the architecture is the same); (2) the Fenit 65-91 degree bin (piece-type accuracy, colour, exact boards) for every model, including the multiset weights with plain crops. Decision rule: if the ChessReD-only upright model (T3) also collapses on the Kripner king (king recall far below the plain-crop T2's 74%), the crop is the cause (fix: headroom that shrinks with elevation); if T3 stays near 74%, the data is the cause.

## 2026-11-16: ILLEGAL-MOVE FLAG v2 (part 3E; design before scoring; CPU on the stored frame probabilities)
Requirement: illegal moves must be detectable. Test real-image illegal-move cases on the held-out single-ply test pairs (multiset ViT-S probabilities, fully automatic corners as in part 2): (1) OUT OF TURN: the true pair (t, t+1) scored with the WRONG side to move at t; (2) ILLEGAL PIECE MOVE: the moving piece at t is relabelled as another piece type of its colour (random, seeded) such that the observed move is illegal for the position the reader believes it is in; (3) two-ply (or longer) jumps between consecutive fetched positions, as in part 1. New statistic (change-based, so a square misread the same way in both frames cancels): 3-class reads (empty / white / black = argmax of P(empty), P(white pieces), P(black pieces)) of frames t and t+1; for a candidate legal move m the expected transition on each square is (class before, class after m); a square MISMATCHES if the expected class changes and the observed one does not change or does not end in the expected class, or if the expected class does not change and the observed read changes. d(m) = number of mismatching squares, d* = min over legal moves; the flag fires when d* >= k. Threshold k = the smallest value giving <= 5% false alarms on true moves of the TRAIN videos (55 videos). Reported: false alarms on true moves and hits on cases 1, 2, 3, on all pairs AND on validator-accepted pairs (closest to the robot's no-hands setting), for YunkerChess and ChessFlow test. Game-level: runs of consecutive single-ply test pairs; the reader follows the game on its OWN chosen moves (the believed position advances by the argmax move, errors propagate); plies-to-first-error distribution (censored at run end) and how many first errors the flag (d* >= k on that pair) catches.

### Part 3B result: crop vs data on the overhead king (Kripner, 259 episodes, 363 frames with the king on files a-f, fixed-camera grid, king called class %)
| model | crop | training data | K | B | Q | other | empty | king occupied / most-occupied = king | move (a) / (b) |
|---|---|---|---|---|---|---|---|---|---|
| ViT-S (T2) | plain headroom | ChessReD | **74** | 3 | 14 | 3 (P1 N0 R2) | 6 | 94.2 / 90.9 | 79.9 / 67.2 |
| ResNet-18 | plain headroom | ChessReD | 33 | 32 | 22 | 10 | 3 | 97.0 / 89.0 | 78.4 / 65.6 |
| ResNet-18 (T3) | UPRIGHT | ChessReD | **7** | 47 | 4 | 25 | 17 | 83.2 / 75.8 | 67.2 / 52.1 |
| BASE (whole-board ROI) | ROI | ChessReD | 33 | 13 | 28 | 13 | 13 | 87.3 / 39.4 | 37.1 / 61.4 |
| ViT-S multiset | UPRIGHT | ChessReD + video | **6** | 62 | 8 | 24 | 1 | 99.4 / 98.6 | 79.5 / 71.4 |
| ViT-S multiset, plain crop at test | plain (weights trained upright) | | 0 | 0 | 0 | 0 | 100 | 0 / 1 | 0.8 / 0 |
Reading: with the SAME backbone and data (ResNet-18, ChessReD only) the upright crop alone drops the Kripner king from 33% to 7% (bishop 32% -> 47%), so the upright crop geometry is a major cause of the king collapse; the backbone (ViT-S plain 74% vs R18 plain 33%) is a second factor; data (ChessReD-only upright ResNet 7% vs multiset upright ViT 6%) shows no extra loss on top of the upright crop. Not separable with existing models: ViT upright ChessReD-only (not trained). The 'plain crop at test' probe on the multiset weights is degenerate (calls everything empty on Kripner and on Fenit: 78.7% squares = the empty share): the weights depend on upright geometry, so it says nothing about the crop effect. On Fenit overhead (65-91 deg, 37 photos) the upright crop does NOT hurt piece type: R18 plain 63.5% -> upright 69.6%; ViT-S plain (ChessReD) 68.7% vs multiset upright 67.9%; so the Kripner king collapse is specific to that camera: its elevation estimate from the corners (the upright crop needs f and the camera position from the corners; near top-down the focal/pose solve is ill-conditioned) and/or the king-vs-bishop look from above. Table of the Fenit 65-91 bin (squares % (CI) / exact / occupancy / colour / piece type among colour-right): BASE 91.5 (89.4-93.8) / 0 / 98.2 / 98.9 / 65.3; R18 plain 91.5 (89.7-93.3) / 1 / 98.8 / 99.6 / 63.5; R18 upright 93.0 (91.6-94.5) / 1 / 99.1 / 99.6 / 69.6; ViT-S plain (ChessReD) 92.9 (91.1-94.7) / 0 / 99.4 / 98.5 / 68.7; multiset ViT-S upright 92.4 (90.8-94.3) / 1 / 99.5 / 95.1 / 67.9; multiset with plain crop 79.6 / 0 / 79.6 / 0 / 0 (degenerate). Whole Fenit (299 photos) squares / exact / type: BASE 92.5 / 13 / 72.3, R18 plain 93.2 / 21 / 72.6, R18 upright 94.6 / 56 / 79.5, ViT plain 94.3 / 39 / 79.4, multiset 95.3 / 81 / 86.3. Suggested fix to test (F): headroom that shrinks with the elevation estimated from the corners, or an elevation-independent plain crop for near-overhead views.
### Part 3D result: samryan18/chess-dataset (MIT; 500 strictly overhead photos, one plastic set on a green vinyl mat; data/samryan18, gitignored)
Names parse to valid FEN placements for all 500 (24 photos carry a `_n` suffix = another photo of the same position: kept, marked; no flipped or rotated copies found: 500 distinct positions up to the 8 board symmetries). Same validated labelling as the video frames (round-2 BoardNet + lattice refinement + FEN-vs-occupancy under 4 rotations; >= 62/64 and >= 6 margin): **484 of 500 accepted (96.8%)**; agreement 64/64 on 270, 63 on 150, 62 on 64; the camera and the FEN diagram orientation coincide (rotation 0 in 482 of 484). QA: 48 random accepted photos checked by eye (contact sheets): grid on the squares and letters on the right pieces in 48/48 (error rate 0/48, upper 95% bound 7.4%). The 16 rejected photos have correct grids and are mostly rotationally symmetric positions (the opening position, whose occupancy cannot fix the orientation: margin rule) or occupancy misreads. Limits: one set, one mat, one camera height; positions are puzzle-like (few pieces) and repeated openings.
### Part 3E result: illegal-move flag v2 (change-based, CPU, multiset ViT-S probabilities; results/pieces/rules/flag_v2.json)
Statistic d* = fewest mismatching squares over the legal moves, comparing the observed change between the 3-class reads of frames t and t+1 with each move's expected change. True moves have a heavy tail (90% have d* <= 3, 5% >= 23) because of hands over the board and grid slips, so the 5%-false-alarm rule picks k = 23-27 (useless: hits = false alarms). The real operating point is read from the curve: YunkerChess test, both frames validator-accepted (749 pairs): false alarms on true moves at d* >= 2: 15.1% (train, accepted: 19.2%), hits: out-of-turn 99.9%, illegal piece type 99.0%, two-ply jumps 99.5%; at d* >= 3: false alarms 10.9%, out-of-turn 96.4%, illegal piece 25.1%, jumps 56.8%. All fetched frames (966 pairs): d* >= 2: false alarms 21.2%, hits 99.5 / 99.1 / 99.5%; d* >= 3: 16.8%, 96.4 / 31.4 / 62.2%. ChessFlow: accepted (364 pairs) d* >= 2: false alarms 12.9%, hits 100 / 98.3 / 99.3%; all (509 pairs) 25.0%, 99.8 / 98.6 / 98.9%. Reading: an illegal move (out of turn, impossible piece move) or a missed position is detected on about 99% of cases at a 13-25% false-alarm rate on true moves (the false alarms are misread frames: hands, occlusion), clearly better than the v1 likelihood gap (6-46% hits). Caveat: out-of-turn and illegal-piece cases are synthetic edits of the believed position on real frames, and the d* >= 2 cases are detected partly by construction (their expected change always differs by at least 2 squares from the observed one), so the false-alarm rate is the number that matters; the robot's no-hands setting should have fewer false alarms but that is not measured here.
Game level (reader follows consecutive single-ply runs on its OWN chosen moves, errors propagate, d* >= 23 threshold from the 5% rule): YunkerChess 224 runs of >= 2 consecutive plies, 41 with a first error (18%), the flag catches 23 of them; ChessFlow 79 runs, 14 first errors, 8 caught. Runs are short (the dataset only has positions that stood still), median 3 correct plies before the first error / run end; the distribution is censored by the run length.

### E2 result: false alarms of the change statistic in a robot-like setting (Kripner fixed camera, no hands; first vs last frame; expected change {source, target}; d_extra = additional squares whose 3-class read changed; fixed-camera grid; results/pieces/overhead/e2_robot_like.json)
| classifier, frames | all 259: d_extra >= 1 / >= 2 / >= 3 | source and target both on a-f (127) | source or target on g-h, arm (132) |
|---|---|---|---|
| multiset ViT-S, single first vs last frame | 66.0% / **22.4%** / **5.0%** | 57.5% / **14.2%** / **3.1%** | 74.2% / 30.3% / 6.8% |
| multiset ViT-S, mean of first 3 vs last 3 frames | 93.8% / 61.0% / 29.7% | 92.9% / 59.1% / 30.7% | 94.7% / 62.9% / 28.8% |
| multiset ViT-S, mean of first 5 vs last 5 frames | 97.7% / 75.7% / 45.6% | 98.4% / 80.3% / 49.6% | 97.0% / 71.2% / 41.7% |
| ChessReD-only ViT-S (T2), single frames | 97.3% / 74.9% / 40.5% | 97.6% / 74.8% / 41.7% | 97.0% / 75.0% / 39.4% |
Reading: with the multiset ViT-S, a fixed camera and no hands, a flag at d* >= 3 extra squares has a 3-5% false-alarm rate on a true change and d* >= 2 has 14% (a-f) to 22% (all) - the same order as the 11-15% on validated YouTube pairs, so hands were not the only source; the remaining false alarms are the arm (its pose differs between the first and the last frame, so some arm squares change class) and weak per-square reads. Averaging the class probabilities over the first/last 3-5 frames did NOT lower the false alarms, it raised them (61-76% at d>=2): the arm is already moving in those frames (frames 1-4 and L-5..L-2 are not the parked pose), so the burst mixes arm positions. The ChessReD-only ViT-S is much worse (75% at d>=2), because it calls arm and cable squares occupied with inconsistent classes. Not measured: the parked arm out of view (the real no-arm-in-view setting would have fewer false alarms); a variant averaging only frames whose image matches frame 0 (stationary arm).

Note (cr3 run): the first cr3 job stalled after epoch 1 (data-loader workers lost under memory pressure; GPU idle for 3.5 h, epoch 1 validation 97.8% vs 94.6% for the original recipe at epoch 1), was cancelled and restarted from scratch with the same recipe (5 workers).

## 2026-11-16: PART 3F design (one GPU run after cr3; written before the run)
Recipe: the multiset recipe (DINOv2 ViT-S/14 fine-tuned, 4 epochs, batch 2 boards, lr 1e-3, same 11,625 video frames, same validation) PLUS (a) samryan18's 484 accepted overhead photos as extra training frames (MIT dataset, one set on a green mat), PLUS (b) the elevation-scaled upright crop `uprightel` (the upward headroom shrinks with the camera elevation estimated from the corners: up = clip(0.9 + 2.0 tan(40 deg)/tan(elev), 1.2, 3.0) squares above the cell centre instead of the fixed 2.9; elevation = the camera height angle from the same homography/focal solve that gives the nadir), PLUS (c) ChessReD x3 if the cr3 run shows that up-weighting ChessReD helps its exact boards without hurting the rest (otherwise x1). Fenit is NOT in training (our only real overhead test); Kripner frames are not in training. Scored on: held-out video frames (accepted), ChessReD test per elevation, ChessQ automatic and verified, Fenit overall and 65-91 deg, Kripner king type / occupancy / moves (fixed-camera grid), compared with the original multiset model by paired bootstrap. Confounds, stated up front: one seed; crop, data and ChessReD weight change together in this single run, so a gain or loss cannot be attributed to one of them (the R18 plain-vs-upright comparison of 3B is the only isolated crop evidence); samryan18 is one set, one mat and one camera height, so any overhead gain may be partly set memorisation (Fenit, a different set and mat, is the guard).

### Part 3C result: cr3 (ChessReD x3) vs the original multiset ViT-S (same recipe otherwise; one seed; paired bootstrap over frames/photos, cr3 - original)
| set | original multiset | cr3 | paired cr3 - original |
|---|---|---|---|
| ChessReD2K test (306), squares / exact | 99.7 / 88.6% | 99.8 / **90.2%** (86.9-93.5) | +0.05 / +1.6 pts (-2.0, +5.2) |
| ChessReD by elevation, exact: 20-30 / 30-40 / 40-50 / 50-60 deg | 66.7 / 96.7 / 90.0 / 57.9 | 66.7 / 95.9 / 92.1 / 68.4 | |
| held-out video frames (1,906), squares / exact | 99.10 / 62.5% | 99.05 / 60.3% | -0.04 / -2.2 pts (-4.3, -0.1) |
| ChessQ automatic (50), squares / exact | 87.2 / 10 | 86.5 / 6 | -0.7 / -8 pts (-18, 0) |
| ChessQ verified (30), squares / exact | 93.9 / 6 | 93.5 / 2 | -0.4 / -13 pts (-27, -3) |
| Fenit (299), squares / exact / colour / type | 95.3 / 81 / 91.8 / 86.3 | 94.8 / 78 / 89.5 / 87.0 | -0.5 / -1.0 pts |
| Fenit 65-91 deg (37), exact / colour / type | 1 / 95.1 / 67.9 | 1 / 94.3 / 68.6 | |
| Kripner king called K (a-f, 363 frames) / most-occupied = king / move (a) / (b) | 5.8% / 98.6% / 79.5% / 71.4% | 4% / 97.8% / 79.9% / 73.0% | |
Reading: tripling ChessReD recovers about 1.6 of the 3.9 exact-board points on ChessReD, which is inside the noise of 306 photos (CI -2.0 to +5.2), and costs slightly elsewhere (video exact -2.2, ChessQ exact down, Fenit squares -0.5). So under-weighting is NOT clearly the explanation of the ChessReD drop (the drop may be partly noise: the original T2 ChessReD-only ViT-S got 92.5% on one seed, the multiset 88.6%, cr3 90.2%); the up-weighting does not touch the overhead king collapse (K 4%). The F run therefore uses ChessReD x1.

Note (F run lost): job 291 (uprightel + samryan18) ran 4h51m without logging epoch 1 and was lost in a reboot. Profiling (src/pieces/real/stress/profile_crops.py, dibs): the uprightel crop path is NOT slow: fwd+bwd 0.246 s/batch vs 0.244 for upright (same peak VRAM 4.05 GB), dataset 0.08 s/item for ChessReD, samryan18 and video items alike (workers 0), dataloader 0.088 s/batch with 3 workers; an epoch should take about 25-30 min. The stall signature (GPU idle, main process at 90% CPU, no epoch logged) is identical to the first cr3 job that also stalled after epoch 1: it is system memory pressure (27 GB used outside dibs, 12 GB swap, 2-3 GB free), which starves the data-loader workers, not the crop. Relaunch with 3 workers, 4.8 GB VRAM reserved, progress logged every 300 batches and the weights saved every epoch.
