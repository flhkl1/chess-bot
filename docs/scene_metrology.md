# On-scene metrology: the robot measures the board and the pieces before it plays

Issue [#90](https://github.com/flhkl1/chess-bot/issues/90), PR #98. Code: `src/robot/scene_metrology/` (generic, numpy + scipy + cv2) and the sim test bed `ik_chess/scripts/metrology_*.py`.

Requirement: nobody measures the set. From the overhead and diagonal cameras (and, when needed, the wrist camera) the robot finds out how big the board and the pieces are, how sure it is, and whether it stands where it can reach every square. It must work for any set and board, so nothing in the pipeline knows a set: the only prior is "a chess piece is a turned (lathe) body, the start position is known".

Frame: millimetres, the robot frame of `src/robot/board_geometry.py` (z up, table z = 0). Images are undistorted first.

## 1. What is measured, how

### Board (`board.py`, builds on #35 / `board_geometry.py`)
| quantity | method | needs |
|---|---|---|
| square size, pose | #35 two-view fit of the 4 playing-area corners | corner pixels (BoardNet + lattice finder; a sim shortcut here) |
| thickness | the side wall facing a camera: along the image of the vertical through a point of the outer top edge the colours run top, wall, table. The half-way points of the two colour steps are two image points; the lower one is back-projected to the table plane, the upper one to the vertical wall plane through it; the height difference is the thickness. Independent of the border and of the camera pose errors | wall colour differs from top and table by >= 20 Lab |
| surface height z | = thickness (board lies on the table), used as a hard prior in the corner fit (the corner-only z drifts with the calibration error) | |
| border width | both images rectified onto the board's top plane. A feature in that plane (the frame's outer edge) appears at the same plane position in both views, anything at another height does not, so the edge strength is the MINIMUM over the two views. The frame ends at the first such edge beyond the squares after which the colour does not return to the frame colour (an inlay stripe returns). Measured on the two sides over ranks 3-6 (free of pieces, median over the lateral extent) | frame colour differs from the table |

If the border cannot be found (frame the colour of the table) it is reported as unknown (`border = null`), the planner and the placement advice assume 50 mm, the widest common one.

### Pieces (`pieces.py`, `segment.py`)
Identity and square of all 32 pieces come from the FEN of the start position, so the image position of every piece's vertical axis is known (square centre + board plane).

1. Segmentation, no trained model: pixels on the known axes (3-12 mm above the base) are piece pixels of that colour; pixels on empty squares (ranks 3-6), on the frame and table beside them and everywhere outside the piece region are background. A nearest-neighbour classifier in Lab, trained per scene, labels the piece region; holes and specks are removed. A colour class whose leave-one-out accuracy is below 0.9 is reported inseparable and not used (it then falls back on the other colour).
2. Joint silhouette fit (analysis by synthesis). One lathe profile per piece TYPE (a height and a radius at every 5 mm from the base, so a taller piece does not move the nodes below it), shared by all instances and both colours, silhouette = union over all 32 pieces (occlusion between pieces needs no depth order). Per-piece centre offsets are nuisance parameters; the knight is a lathe body plus a head box (length, width, z range) with a heading per piece (8-start search, then least squares). Residuals are chamfer-style distances along fixed rays from each piece (40 uniform rays plus a fan along the image of the vertical axis, so a king's thin cross counts), continuous in the parameters. A weak generic Staunton prior and a smoothness term regularise what no camera sees.
3. Baselines kept for comparison: **A** single-view metrology on the board plane (top = last piece pixel along the image of the vertical axis, height from the projection); **B** two views: the far edge of a top face of radius r is seen at height + r tan(elevation), so two elevations give height and cap radius.
4. **C** wrist close-up: `wrist.py` adds extra silhouette layers (a close side look at the king, queen or rook) to the same fit; used when the sigma of a critical dimension is above what the planner needs.
5. Uncertainty: Gauss-Newton covariance of the fit, mapped to calibrated sigma by `sigma_total^2 = (a sigma_fit)^2 + b^2` with `a`, `b` fitted on half of the sim bench and checked on the other half.

### Output: `scene_profile.json`
Schema (agreed with the IK agent, all metres): `board{square, border, thickness, top_z, pose{x,y,yaw_deg}, *_sigma}`, `pieces{K..P}{height, base_radius, max_radius, crown_radius, profile[[z,r]] on 5 mm slices, r_sigma[], margin, cross_*, head_*}`, `placement_advice`. Sample: `docs/scene_profile_sample.json`. `profile.to_piece_set()` gives the `register_piece_set` arguments, `profile.inflate(k)` a planning-safe copy (radii and heights + k sigma).

### Placement advice
`placement_advice()` compares the gap from the pan axis to the playing-area near edge with the arm agent's reach window for the MEASURED square size, border and king height (`reach_windows.json`, from the board-size sweep of #31; a taller king needs more room at the near edge) and returns "move the board N mm toward / away from the robot", a lateral offset and the yaw.

## Results & presentation

- Deck (committed, overview `01_overview.png`): [results/scene_metrology/feh/](../results/scene_metrology/feh/); open it with `cd results/scene_metrology/feh && feh --caption-path captions --scale-down --auto-zoom -g 2300x1450 --sort name *.png`.
- Issue [#90](https://github.com/flhkl1/chess-bot/issues/90), PR #98. Tests: `tests/test_scene_metrology.py` (geometry, no MuJoCo). Entry in [RESULTS.md](../RESULTS.md).
- Reproduce: `ik_chess/scripts/metrology_render.py` (MuJoCo + EGL, through dibs) saves cases; `metrology_eval.py` estimates and scores them (CPU, dibs); `metrology_report.py` aggregates and calibrates sigma; `metrology_decision.py` compares planner decisions; `metrology_deck.py` builds the slides.

**Bench**: 22 sim scenes (11 library sets x 7 board styles; two cameras rendered at 1280x720, estimated calibration +-0.5 deg / 1.5 mm, sensor noise 2.5/255, lighting varied, arm parked in its imaging pose). Errors are estimate minus truth, raw (no bias correction), the knight is scored as its envelope (body + head tip).

| dimension | type | median abs err mm | 95th pct mm | bias mm | held-out median after bias correction | held-out 95th after correction |
|---|---|---|---|---|---|---|
| height | king | 2.54 | 14.18 | -3.53 | 1.93 | 11.01 |
| height | queen | 4.42 | 9.71 | -4.90 | 2.47 | 5.35 |
| height | rook | 1.34 | 2.95 | -0.86 | 0.93 | 3.72 |
| height | bishop | 2.14 | 3.93 | -2.18 | 0.92 | 2.51 |
| height | knight | 4.97 | 6.83 | -4.70 | 0.90 | 3.55 |
| height | pawn | 3.65 | 6.07 | -2.47 | 1.42 | 6.80 |
| base_radius | king | 1.86 | 4.15 | -2.11 | 0.54 | 3.79 |
| base_radius | queen | 0.60 | 6.71 | -0.50 | 0.83 | 6.97 |
| base_radius | rook | 1.96 | 3.84 | -2.19 | 0.56 | 1.79 |
| base_radius | bishop | 1.14 | 2.80 | -1.28 | 0.49 | 3.36 |
| base_radius | knight | 1.40 | 4.18 | -1.76 | 0.60 | 4.08 |
| base_radius | pawn | 1.43 | 2.36 | -1.47 | 0.34 | 0.96 |
| max_radius | king | 1.29 | 2.14 | -1.43 | 0.34 | 0.95 |
| max_radius | queen | 0.70 | 1.14 | -0.26 | 0.47 | 1.22 |
| max_radius | rook | 1.28 | 2.20 | -1.34 | 0.28 | 0.90 |
| max_radius | bishop | 0.71 | 1.76 | -0.77 | 0.33 | 1.29 |
| max_radius | knight | 3.68 | 5.57 | -1.95 | 2.20 | 9.19 |
| max_radius | pawn | 1.15 | 1.88 | -1.20 | 0.30 | 0.77 |
| crown_radius | king | 1.02 | 2.47 | -0.58 | 0.92 | 2.92 |
| crown_radius | queen | 0.91 | 2.63 | -0.32 | 0.71 | 2.90 |
| crown_radius | rook | 0.62 | 2.51 | -0.83 | 0.56 | 1.67 |
| crown_radius | bishop | 1.31 | 2.85 | -1.34 | 0.34 | 1.62 |
| crown_radius | knight | 1.97 | 7.90 | +0.61 | 2.04 | 9.30 |
| crown_radius | pawn | 0.92 | 2.34 | -1.23 | 0.42 | 1.10 |

| board quantity | n | median abs err mm | 95th pct mm |
|---|---|---|---|
| square size | 22 | 0.20 | 0.43 |
| thickness | 22 | 0.14 | 5.78 |
| border width | 19 | 1.20 | 1.94 |
| surface height | 22 | 0.20 | 4.89 |
| surface height, corners only (#35) | 22 | 1.75 | 5.33 |
| a1 corner (frame error of the estimated calibration) | 22 | 3.61 | 7.37 |

Border unknown on 3 scenes (frame the colour of the table / black on black).

| height error, median / 95th pct mm | A single view | B two views | joint silhouette fit |
|---|---|---|---|
| king | 12.6 / 35.7 | 13.2 / 43.6 | 2.5 / 14.2 |
| queen | 4.2 / 21.5 | 6.7 / 41.9 | 4.4 / 9.7 |
| rook | 7.6 / 16.7 | 17.1 / 36.3 | 1.3 / 3.0 |
| bishop | 2.7 / 14.2 | 10.5 / 35.2 | 2.1 / 3.9 |
| knight | 2.5 / 13.4 | 10.5 / 33.7 | 5.0 / 6.8 |
| pawn | 8.3 / 19.6 | 18.5 / 46.5 | 3.7 / 6.1 |

**Uncertainty calibration**: sigma_total(dim, type) = hypot(fit sigma, floor(dim, type)), floor = RMS error on a random half of the scenes; on the other half (20 random splits) 70 % of errors are inside 1 sigma (68 % ideal) and 95 % inside 2 sigma (95 % ideal); the 95th percentile of |z| is 2.04, so k = 2.0 sigma gives 95 % coverage.

### What the numbers say
- **The board** is measured well on every board where the frame differs from the table: square size 0.2 mm, thickness 0.1 mm, surface height 0.2 mm (the wall measurement replaces the corner-only height, which is 1.7 mm median / 4 mm 95th with the estimated calibration), border 1.0 mm median. It fails, and says so, on a frame the colour of the table (border `null`, the planner and the advice assume 50 mm) and on a black wall under a black frame (thickness flagged unreliable, the corner height is kept).
- **Joint silhouette fit versus the naive estimators (heights, median / 95th percentile, mm, A / B / joint)**: the joint fit has by far the best 95th percentile for every type (king 15 vs 37 / 47, rook 2.4 vs 17 / 36, pawn 5.0 vs 20 / 47) and the best median for king, rook and pawn (2.9 / 1.3 / 3.6 vs A 10.6 / 7.6 / 8.4), but NOT for queen (4.5 vs A 3.5) and knight (5.1 vs A 2.6), where the single-view axis top has the lower median and a much worse tail, and it ties for the bishop (2.2 vs 2.6). The cap bias of A and the merged neighbours of both views wreck a per-piece top in the tail, while shared per-type profiles over 32 pieces and two views absorb them. Method B (height and cap radius from the two elevations) is the worst: it solves a difference of two noisy numbers.
- **Radii and heights are biased low by ~1-2 mm**, the safe direction for nothing (a collision model that is too thin). The bias is the same sign in almost every cell, so a bias table fitted on half of the scenes and applied to the other half cuts the median error to 0.3-0.4 mm for the max radius of rook, bishop, king, pawn and to 0.7-0.9 mm for the rook / bishop / knight height (columns on the right). The bias file ships with the code (`bias.json`) and `build_profile` applies it (and the king floor below) to the profile it writes, flagging `meta.corrections`; the sigmas are the fit sigma plus the bench floors.
- **What is NOT good enough**: the king height 95th percentile (11-15 mm; the median is 2-3 mm) and the king / queen crown radius 95th percentile (3 mm). A king's cross is about 3 pixels wide at 1 px per mm and is lost by the colour segmentation in some scenes; the queen's finial likewise. That is exactly the case the wrist rule triggers on (`profile.wrist_needed`: k sigma above 3 mm for the king height or 1 mm for the crown radius). The wrist close-up as built here gives a small gain on the crown radius and none on the height (slide 10); the first batch of views was poor (rolled camera, gripper jaws in the picture), the view planner now inverts the view (distance, elevation, azimuth, upright image) and checks a ray-cast line of sight, and the re-render is queued.
- **Knight**: modelled as a lathe body plus a head box; exported as its ENVELOPE (every slice in the head's height range reaches the head tip), which is conservative. The heading is not trusted (front and back are not separated; `has_head_orientation` is false), so the planner should treat the knight as a cylinder of the envelope radius. Its error is the largest of any piece (max radius 3.4 mm median).
- **Uncertainty**: the fit's own sigma is 0.3-0.5 mm and meaningless next to the real errors, so sigma_total = hypot(fit sigma, floor(dimension, type)) with the floor the RMS error on a random half of the scenes. On the other half, over 20 random splits, 67 % of errors fall inside 1 sigma and 94 % inside 2 sigma, so MIN_CLEAR + 2 sigma is a calibrated 95 % margin. This calibrates the pipeline on THIS bench (sim, these sets, these boards); a real set needs one calibration run.

### Planner decisions from the estimated profile
**56 decisions over 7 runs (castling rook grip O-O and O-O-O, six start grasps each): 54 agree with the true set, 2 dangerous.** Each case is planned from the estimated profile and the joint path is then checked against the TRUE geometry.

| set | variant | cases | agree | dangerous | false alarms | king est / true mm | min true clearance of the estimated plans (mm) |
|---|---|---|---|---|---|---|---|
| dgt_plastic_95 | k = 2.1 (collision AND grasp inflated) | 8 | 8 | 0 | 0 | 100 / 95 | 0.72 |
| dubrovnik_375 | k = 2.1 (collision AND grasp inflated) | 8 | 8 | 0 | 0 | 100 / 94 | 1.89 |
| fide_c02 | k = 2.1 (collision AND grasp inflated) | 8 | 8 | 0 | 0 | 106 / 95 | 0.34 |
| fide_c02 | k = 0: point estimate, bias-corrected, NOT inflated (under-sized model) | 8 | 7 | 1 | 0 | 95 / 95 | -0.59 |
| fide_c02 | k = 2.1 + king floor | 8 | 8 | 0 | 0 | 99 / 95 | 0.34 |
| uscf_regulation | k = 2.1 (collision AND grasp inflated) | 8 | 8 | 0 | 0 | 100 / 95 | 2.18 |
| uscf_regulation | k = 0: point estimate, bias-corrected, NOT inflated (under-sized model) | 8 | 7 | 1 | 0 | 95 / 95 | -0.11 |

- fide_c02 / k = 2.1 (collision AND grasp inflated) / grasp_d8: truth plan 0.94 mm, estimated plan 0.78 mm planned, 0.34 mm on the TRUE set (below the 0.4 mm lowest tier)
- fide_c02 / k = 0 / grasp_d8: truth plan 0.94 mm, estimated plan 2.46 mm planned, -0.59 mm on the TRUE set -> DANGER (penetration)
- fide_c02 / k = 2.1 + king floor / grasp_d8: truth plan 0.94 mm, estimated plan 0.78 mm planned, 0.34 mm on the TRUE set (below the 0.4 mm lowest tier)
- uscf_regulation / k = 0 / grasp_d8: truth plan 1.07 mm, estimated plan 2.35 mm planned, -0.11 mm on the TRUE set -> DANGER (penetration)

The k = 0 rows are the only test of an UNDER-sized model (the estimate is the bias-corrected point value, king 95 mm vs 95 true): there the planner is wrong once per set, on the queen grasp (d8), where the estimated plan penetrates the true queen's collision hull by 0.1-0.6 mm. With the k = 2.1 inflation (the margin the calibration says gives 95 % coverage) every case agrees and none is dangerous, at the price of a king modelled 5-11 mm too tall (the inflated profile must be used for collision hulls only, see the interface contract). dgt_plastic_95 has no k = 0 run, and its first job failed in the second phase with no traceback in the log (exit 1, cause unknown); a rerun of that phase alone succeeded.

### Real-camera resolution
- The sim cameras are the real rig's (overhead 1280x720, 74.9 deg HFOV, f = 836 px; diagonal f = 869 px): the board centre is 0.93-1.3 px/mm (a 55 mm square is 53 px, a 44 mm square 50 px), a 95 mm king is 62 px tall in the overhead view (0.66 px/mm vertically at 54-56 deg elevation) and 122 px in the diagonal view (1.28 px/mm at 24 deg). So 1 mm is about 1 px: the 1-2 mm radius errors of the bench are 1-2 px edge errors (segmentation edge bias ~0.4 px on top of the AA threshold, the fit's own bias), and the thin cross (3 mm) is 3 px.
- Closed loop (perfect classification, ideal calibration, 10 % boundary-pixel flips) the heights are within 1.6 mm (mostly under 0.8 mm) and the radius profile rms 0.35-2.7 mm from 640 to 1920 px wide, with no trend over resolution, i.e. the fit itself is not resolution-limited above ~960 px; the remaining error is the shape model and the part of the silhouette no camera sees. Doubling the resolution (1920x1080 = 1.5 px/mm) would halve the edge errors but does not remove the thin-cross loss; the wrist camera (640 px, HFOV 74.9 deg) at 15 cm gives ~2.8 px/mm, 3x the diagonal view, for the pieces that need it.
- Sub-pixel accuracy: the chamfer residuals are continuous in the parameters (anti-aliased silhouette, signed-distance field), the fit reaches ~0.3 mm (0.3 px) in the closed loop and ~1 mm (1 px) on rendered images with segmentation, sensor noise and calibration error.

### Knight head (3 scenes, 12 knights)
Head length error -6.8 to +7.0 mm; heading error 87 deg median |err| over 12 knights (individual errors 4, -137, 173, 40, 151, 14, 54, -120, 111, -63, 43, -170): indistinguishable from random. The head box length is only roughly right and the heading is NOT measured, which is why the exported knight is its envelope and `has_head_orientation` is false.

### King height: the tail and the FIDE prior
King height errors on the bench (mm, sorted): -14.6, -14.6, -6.5, -4.3 ... 0: two scenes lose the thin cross, and the generic calibrated floor leaves 9 % of scenes beyond 2 sigma for this one cell, so the king height alone is NOT covered by it. The castling carry lifts the rook over the king, so an underestimated king is the dangerous direction. `profile.king_floor` (applied by `build_profile`): the king is always taller than the queen (FIDE C.02: 95 vs 85 mm; 8-15 mm gaps in all 11 library sets), so K height := max(K, Q + 7 mm), missing slices added at the last radius, sigma 2.2 mm. HELD-OUT result (margin fixed at 7 mm beforehand, bias fitted on one half of the scenes, scored on the other half, 200 random splits): median |error| 1.6 mm, 95th percentile 4.3 mm, 2.6 % of kings under by more than 3 mm, 5th percentile of the per-split worst case -4.2 mm. (In-sample on all 22 scenes: median 1.5, 95th 3.3, worst -3.0 mm.) The gap statistic itself comes from the same 11 sets as the bench, so a set with a king < 7 mm taller than its queen would not be protected. The direct measurement of the cross (a horizontal wrist side-look at the king top) is the planned fix for the tail in the image itself.

### New scenery (PR #102): what changed for the measurements
Same 14 scenes, seeds and calibration draws, rendered with the old look and with the new scenery (oak table, veneer squares with grain, cherry frame with coordinates, glossy ivory / ebony pieces, felt trays, key / fill / rim lights), same pipeline; slide 12, data `results/scene_metrology/data/scenery_delta.json` (+ `ev6_newscenery`, `locate_newscenery`). The colour segmentation (nearest-neighbour in Lab trained per scene on pixels whose class is known) was NOT fooled by the wood grain: the piece masks held up and the silhouette fit did not regress as a whole.
- **Better**: max radius (every type, median 0.6-1.4 -> 0.6-1.0 mm, 95th 1.7-3.2 -> 1.2-1.9), king height 95th percentile 14.6 -> 8.3 mm, queen height median 5.8 -> 3.2 mm, base radius.
- **Worse**: crown radius medians (king 1.0 -> 1.2, queen 0.9 -> 1.4, rook 0.7 -> 1.5 mm; 95th 2.5-2.7 -> 2.8-5.3 mm), pawn / rook height 95th percentile (5.3 -> 6.8, 2.4 -> 4.8 mm), bias of the crown radius more negative (the gloss and the soft shadows eat the thin crowns).
- **Regression on the board**: the wall of the veneer board has the colour of the oak table, so the wall-to-table step that gave a 0.1 mm thickness is gone: thickness measurable on 11 of 14 scenes (median error 1.2 mm), and where it is not the surface height falls back on the corner fit (median 2.7 mm, 95th 5 mm, versus 0.12 / 2.4 before; mostly the camera-frame error of #35's corner fit, the wall measurement was independent of it). Two things are in the code for this: an implausible thickness (more than 8 mm from the corner-only height) is dropped instead of dragging the plane (the first new-scenery run crashed on a 62 mm 'thickness'), and `Fit.fit_z0` lets the pieces' own bases correct the plane (no measurable effect here). Border: median 0.8 mm, one scene far off (95th 17 mm; the frame now carries printed coordinates).
- **locate_pieces** is unchanged or slightly better (median 1.33 vs 1.36 mm, 95th 4.4 vs 5.2, detection of offsets > 3 mm 85 % vs 87 %, false alarms 4 % vs 6 %).
- Not fixed: the crown-radius and thin-feature losses. The wall regression is fixed in metrology-2 (next section).

### Follow-ups on the new scenery (metrology-2)
- **Board wall.** The earlier "wall has the table's colour" diagnosis was incomplete: on the new scenery the wall is a thin DARK strip (lightness ~5-10) between the bright frame and the table. `board._dark_strip_edges` takes the half-level crossings on both sides of the lightness minimum, snapped to the steepest gradient within 3 px, as the wall's top and base edges (the generic colour-step cue stays as the fallback). The wall base on the table plane is also the board's outer edge, so the border is now taken from it when the thickness is reliable (the printed frame coordinates no longer fool it). Same 14 scenes: surface-height error median 2.74 -> 0.26 mm (95th 5.0 -> 2.0), thickness measurable 14/14 (median 0.25 mm), border error max 17 -> 2.7 mm (median 0.37). Known failure: black board on black table (old-scenery `bauhaus_2in_black_vinyl`: thickness +7.3 mm, border +18.8 mm); the `_plausible` gate does not catch it.
- **Bias and floors re-fitted** on the 14 new-scenery scenes (`bias.json`, `sigma_floors.json`; data `results/scene_metrology/data/ev7_newscenery`, `report7`). Held-out (7/7 split, 20 draws) median |error| raw -> corrected: king height 2.7 -> 1.3, queen height 3.7 -> 1.7, bishop height 2.2 -> 0.5, pawn max radius 0.73 -> 0.19 mm; 95th percentiles of knight / pawn / queen / rook height do NOT improve (knight 7.3 -> 11.6 mm), so those floors stay large. Calibration coverage with the new floors (k95 1.91): 1-sigma 63 %, 2-sigma 96 %. Only 14 scenes: small-sample caveat.
- **Decision test on the new scenery, k = 2.1** (`results/scene_metrology/data/dec7`, 14 decisions: castling rook grip both sides + 6 start grasps, 2 sets): 13 agree, 1 dangerous, 0 false alarms. The danger is fide_c02 d8 (queen): the true set has 0.73 mm clearance there, the estimated plan penetrates the true geometry by 1.65 mm (king height estimate 99.2 mm vs 95). uscf_regulation d8: estimated plan 0.34 mm true clearance (below the 0.4 mm tier, no penetration). True-set clearances are small on the back rank (uscf castling 0.43 / 0.49 mm, d8 0.79 mm, c8 0.81 mm; fide_c02 d8 0.73 mm, c8 1.03 mm): a finger geometry limit, not a metrology one.

### Board consistency: `board_geometry_uncertain` (metrology-3)
`board.board_consistency` compares the independent witnesses of the board-top height and border: wall thickness, the corner-fit plane of the two views, per-view wall heights, the wall-base border against the frame-edge border (and the piece-base plane, see below). Hard disagreement (thickness vs corner fit > 7.5 mm; wall vs frame border > 4 mm unless the dark-strip cue and the corner fit both back the wall; piece bases vs used height > 4 mm) or two soft ones (views differ > 6 mm, only the generic colour-step cue, thickness vs corner fit > 4.5 mm) sets `board.board_geometry_uncertain = true` in `scene_profile.json`: the thickness is dropped (`null`), `top_z` falls back to the corner-fit height with the candidate range as its sigma, the border to the smaller candidate, and `board.fallback.action` says what to do (a wrist look at the board edge, or ask the user to confirm the board height). Black board on a black frame (old-scenery `bauhaus_2in_black_vinyl`, wall reads 17.3 mm for a true 10 mm, 0.1 mm spread): flagged (wall-base border 30.8 vs frame-edge border 13.2 mm, generic colour step only, thickness 5.7 mm from the corner fit); fallback height 11.6 mm (true 10), range 11.6-17.3 mm. On the other 29 bench scenes (16 old + 13 new-scenery scenes with a wall reading) no scene is flagged; the thresholds were set on these same scenes, so this is a tuning-set result. Not detected: `uscf_regulation_green` (new scenery), thickness 3.3 mm off, all witnesses agree within their tolerances. Honest limit: the piece-base witness (`plane_from_bases_mm`, a one-parameter plane fit of the 32 piece bases) does not move in practice (shift ~0.004 mm on four scenes, including the black-vinyl one that is 1.7 mm off), so it adds nothing yet; the check does not depend on it.

### Wrist close-up, second attempt
The view planner now inverts the view (piece mid-height on the optical axis at 14-25 cm, upright image, looking down at most 55 deg) because a 5-joint arm cannot put the camera at an arbitrary pose: low side looks near the base are not reachable (wrist flex and roll at their limits). It finds views, but they are steep, very close and the gripper jaws are in the picture (slide 10 shows the earlier batch; the new one in the new scenery: on 3 scenes the king / queen heights and crown radii are unchanged in 2 and the king gets worse in 1 (crown +4.2 mm, height -5.8 mm)). Net: the wrist close-up as built gives NO gain; it needs a better mount-aware view planner (jaws out of the frame) and a wrist segmentation that does not mistake the jaws for the piece. The king-height prior (K >= Q + 7 mm) remains the protection.

### Using the profile in the planner (interface contract)
- **Jaw stand-off AND opening (contract change, metrology-3).** The decision test split every sub-millimetre bar into target margin and neighbour clearance (`results/scene_metrology/data/dec8`): all of them, including fide_c02 d8 (-1.65 mm), are the gripper against the TARGET piece (`r0_gripper|b_Q_0`); in no row does a neighbouring piece limit the plan (neighbour clearance: no contact within the margin, or 8.6 mm for the estimated uscf kingside castle); the only non-target limit is the jaw against the board slab in the two uscf castling rows of the TRUE-set plan (0.45 / 0.60 mm). The planner takes the radius AT the grip height (`spec()` -> `rg`) for the fixed pad's stand-off (`tcp_from_center`: `r_g + 2.8 mm`) and the opening (`2 rg + open_extra`), but the jaw column descends past the crown, which on the bench is up to 5 mm wider (fide_c02 queen: estimate 8.6 mm vs true 13.9 mm above the grip). Use `profile.jaw_opening(profile, letter, grip_height_m, k=2.1, margin_mm=2.0)` -> `descent_radius_upper_m` = `max over z >= grip of (r(z) + k sigma(z))`, sigma = max(slice sigma, crown-radius floor), from the bias-corrected NON-inflated profile, and plan with `rg_plan = max(rg, descent_radius_upper_m + margin)` for BOTH the stand-off and the opening. Widening only the opening does NOT help (`dec9`: d8 unchanged at -1.65 / 0.34 mm). With stand-off + opening (`dec10`, k = 2.1, margin 2 mm): the estimated plan's true clearance rises in every case: fide_c02 d8 -1.65 -> 0.92 mm (danger gone), uscf d8 0.34 -> 3.32 mm, others +0.5 to +6 mm (e.g. e8 3.4 -> 7.9, a8 3.6 -> 8.4); 14 decisions: 12 agree, 0 dangerous, 2 false alarms. The cost: the b8 knight grasp becomes infeasible in both sets (the knight's heading-less head envelope, 22-26 mm upper bound, does not fit between the neighbours). Exempt knights from the upper-bound stand-off (grip the base collar; use the lathe BODY radius above the grip, not the head envelope) until the heading is measured. The point estimate stays the source of the grip height and of the closure (`closure_radius_m`).
- Use `inflate(profile, k)` ONLY for the collision hulls (every radius and height + k sigma, k = 2.1 gives 95 % held-out coverage on the bench). Take the GRASP height and the jaw opening from the bias-corrected POINT estimate: the planner scales the grasp height by the registered piece height and derives the opening from the radius at the grasp height, so feeding it an inflated profile grips a real 95 mm king about 20 % too high and opens the jaws wider. The decision test below registers the inflated profile for everything (collision AND grasp), which is why its estimate is conservative.
- Frame: the profile's frame is the robot-0 frame (origin = the arm origin, the pan axis 38.8 mm ahead on +y), as `Layout.from_board_model` expects.

### Limits and open items
- The slides are rendered at 1280x720 (the 1080p render job is queued behind other agents' jobs). Slide 09b rests on 2 scenes: no trend is visible up to +-1 deg / 3 mm, nothing more. `profile.wrist_needed` (the rule that decides when a wrist look is needed) is a function only; nothing calls it yet.
- Sim only: no real photo has been measured yet; the segmentation is a per-scene colour classifier (a black set on a black board, or ivory on cream, will be flagged inseparable, not solved); the board corners are the #35 sim shortcut (projected true corners + 0.4 px).
- The bench is 19-22 scenes, the calibration of sigma and the bias table are fitted on it; they should be refitted when a real set is available.
- The knight heading and the wrist planner need more work (above). The planner decisions are a plan-only test (castling rook next to the king, six start grasps) on 4 sets.
- `load_scene_profile` in ik_chess is not built; `profile.to_piece_set` / `inflate` / `apply_bias` / `knight_envelope` / `apply_floors` give the `register_piece_set` arguments (native units, `dz`), see `ik_chess/scripts/metrology_decision.py` for the use.
