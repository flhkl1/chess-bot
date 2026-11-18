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

RESULTS_PLACEHOLDER
