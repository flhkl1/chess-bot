# ChArUco markers on the simul table (DRAFT)

User request 2026-12-05: markers on the table, so the cameras and the robot always know exactly where they are. The rail is semi-accurate on purpose (servo and belt, no carriage encoder), so **vision gives the platform position**. Inputs: `docs/SIMUL_TABLE_BUILD.md`, `docs/SIMUL_RAIL_OPTION_C.md` (both on branch `rail-build-manual`, not yet on main). Code: `tools/simul_charuco/charuco_table.py` (layout, PDFs, figure), `src/robot/charuco_localizer.py` (localiser and mapping), `src/robot/sim_table_render.py`, `tests/test_charuco_localizer.py`.

**Status: design and simulation only. Nothing is printed, nothing is tested on the real table or with the real cameras.** Numbers marked "sim" come from rendered images with pinhole cameras, no lens distortion, no print error.

![plan](simul_charuco_plan.png)

## 1. Design

**Dictionary:** `DICT_4X4_250` (OpenCV). 4x4 rather than 5x5 because the markers are small and far: a 24 mm marker has 6 cells of 4 mm, which is about 4.5 px per cell at the far rank (1.4 px/mm, option C). The price is a lower inter-marker Hamming distance, so the detector accepts only ids in the table map, needs 2 markers per tile, and runs with `errorCorrectionRate` 0.3; the pose solve is robust (Huber) against a stray id. (Jack's intrinsics board in `calib_charuco.py` uses `DICT_5X5_100`: no id clash.)

**Tile:** 3 x 6 squares, square 30 mm, marker 24 mm, so **90 x 180 mm**, 9 markers, 10 inner corners. Small enough for one Letter or A4 sheet at 100 % on a home printer. Two tiles end to end (5 mm apart) make a 90 x 365 mm **panel**. Each tile is its own ChArUco board with its own ids; the mapping step solves every tile's pose separately, so a butt joint costs nothing.

**IDs, unique over the whole table:** tile `t` (0 to 15) owns ids `10t .. 10t+8`; 144 ids used, ids 160 to 249 are spare. A detected id therefore names its tile (`id // 10`) and a tile belongs to exactly one place.

| panel | place | tiles (ids) |
|---|---|---|
| N1, N2, N3 | gap 1, 2, 3 of the +y row, centred on the board depth | N1a 0-8, N1b 10-18, N2a 20-28, N2b 30-38, N3a 40-48, N3b 50-58 |
| S1, S2, S3 | same gaps, -y row | S1a 60-68, S1b 70-78, S2a 80-88, S2b 90-98, S3a 100-108, S3b 110-118 |
| T1, T2 | side table / graveyard, flanking the slots, 250 mm or more apart | T1a 120-128, T1b 130-138, T2a 140-148, T2b 150-158 |

**Where, and why there:** the table is full. 4 boards of 508 mm and 3 gaps of 130 mm leave **8.2 mm** at each end; the outer margin is 26.6 mm; the 75 mm rail strip holds the tubes at y = +-41 and the saddle feet, and the platform covers it (450 x 150 mm), so **no markers go in the strip** (the feet leave about 14 mm if they are 40 mm across: too thin; check against the saddle STL). The only free ground is the six gap strips, 130 x 508 mm each. A panel is 90 wide, so 20 mm stay free each side for a board that is dropped 10 mm off (plop-and-play, #429): **give the boards corner stops or tape marks**, or a board will cover a panel.

**Resolution at the platform cameras** (option C: z 700, x -365 and -215, y +-75, 81 degrees on 1920 px): `tools/simul_charuco/charuco_table.py check` projects all tile corners; at the working distance a 4 mm cell is 4 to 6 px along the view and the 30 mm squares are 30 to 45 px, so corner refinement works (the sim renders show clean detections at every stop).

**What each stop sees** (`check`, tiles with all four corners in frame and 3 px per cell, +y pair; the -y pair mirrors it):

| stop (board) | tiles seen, either camera |
|---|---|
| 1 | N1a, N1b |
| 2 | N1b, N2a, N2b |
| 3 | N2b, N3a, N3b |
| 4 | N3b |

The end stops see one panel per row, and **both pairs count** (the platform is rigid), so every stop has the +y and the -y panels. Ten corners are enough for the three-parameter fit (the platform sits on a rail: x, y, yaw), but the end stops are the weak ones; **#400 should measure the end-stop error**. Fallback if it exceeds 1 mm: tiles on the end faces of the table, or shrink the gaps to 110 mm and put a tile pair in each end margin (38 mm).

**The arm and the platform never cover all of them.** (1) The platform covers only the strip, where there are no markers. (2) The arm works over one board of one row at a time; the **other row's pair looks at the other row's panels, which the arm never reaches**, so one pair always has an unobstructed view. (3) Panels are outside every board's footprint, so the arm shadows them only by line of sight; option C's ray check found 0 of 18 board rays blocked with the arm parked. Capture stills with the arm parked anyway (the mast needs 2 s to settle). **Occlusion study (sim, `tools/simul_charuco/occlusion_study.py`, dibs job 11732):** crude arm silhouette (parked 140 x 350 mm; a 70 mm link reaching 250 to 480 mm toward the row, leaning +-25 degrees, toward the other row, and along the rail) plus the platform plate, projected into all 4 cameras at the 4 stops, exact map. **0 of 28 failed, 0 of 28 degraded above 1 mm, worst error 0.70 mm** (stop 1, link leaning toward the neighbour gap, 40 corners left of 80). Stops 2 and 3 keep 110 to 154 corners, stop 4 keeps 70. **No layout change needed**; the end stops are still the thinnest. The silhouette is boxes, not the real arm meshes, and the arm is placed by my guess (base at platform x +40); the reach agent's real sweeps would be the proper check.

**Conflict found in option C:** it plans "table markers up to 100 mm beyond" the far rank. The table has **26.6 mm** beyond a 20 in board, so those markers do not exist; this design uses the gaps instead. Option C's view check should be re-read with that in mind.

**Side table (graveyard).** The docs do not fix its position, so the figure draws it schematically. Rule: two panels (T1, T2) on opposite sides of the slot field, so the wrist camera sees at least one when the arm shadows the other; same print, same ids, mapped like the rest (the mapping step initialises unknown tiles from their first view). **Wrist-camera localisation:** `CharucoTableLocalizer.wrist_pose(frame, cam, prior=None)` returns the camera's 6-DOF `T_table_cam` and a 6x6 covariance from any tiles in view, T1/T2 included (`TileMap.with_side_table(x, y_mid)` gives a starting layout; the real T positions come from `build_map`). Sim (1280x720, 80 degrees, 260 to 320 mm up, over gap N2 and over the slot field, one tilted): under 1 mm and 0.3 degrees, with or without an FK prior; over bare table it raises `LocalizationError`. The Dec 3 real wrist frames got no pose over the side table because nothing was there to see: these tiles are the fix. Not tested on real frames; the wrist camera's own intrinsics and the gripper-frame calibration (carried over from Jack's) are inputs.

## 2. Printing and mounting

- **Home printer works.** Letter or A4, one tile per page, **100 % / actual size, never fit-to-page**. `python3 tools/simul_charuco/charuco_table.py pdf OUTDIR --paper letter` writes `tile_*.pdf` (16 pages) and `ALL_TILES.pdf`, 25 px/mm so a 30 mm square is exactly 750 px. `--paper a3` or `tabloid` also fit; tiles are always one per page (a print shop could do panels as one piece, the mapping does not need it).
- **Scale check, every sheet:** each page has a 100 mm ruler bar with 10 mm ticks. Measure it with a steel rule or calipers; it must read 100.0 mm within 0.3 mm. Printers scale pages by 0.1 to 0.5 % even at "100 %". **Write the measured value on the back.** A constant scale error is not fatal (the mapping step takes the tape distances as a scale, section 4) but a different error per tile is, so print all tiles in one job on one printer.
- **Paper:** matte laser print on plain paper or matte sticker paper. Matte, never glossy: glare destroys detection at these angles. Black fill must be dense (laser toner is best; inkjet pigment on plain paper is fine; photo paper is glossy: no).
- **Glue flat:** cut on the crop marks, spray adhesive (3M Super 77, thin coat on the paper back, wait 30 s, lay from one edge to avoid bubbles, roll with a card). Or sticker paper (no glue). Press from the centre out; **a bubble is a mapping error**, redo that tile. The OSB is rough: sand the strip and put a coat of flat white paint or a 2 mm hardboard strip under each panel if the texture shows through (not tested).
- **Protect:** matte self-adhesive laminate sheet over the tile (never gloss). Not priced here (no listing read). Edge-seal against peeling where the chess boards slide.
- **Cost (listings read 2026-12-05, search snippets, prices vary):** 3M Super 77 spray, Home Depot: 13.8 oz about $13.01, 7.3 oz about $6.47. Avery 3383 matte white sticker paper, 15 sheets: Staples about $14.89 (Quill $17.99; one listing says inkjet only, check laser use). One 16-tile job is 16 sheets. With plain paper from the printer drawer and a can of spray adhesive the total is **about $6 to $13**; sticker paper adds about $15 and replaces the spray.

## 3. Mapping: use bundle adjustment, not the tape

**Recommendation: map the tiles from images (bundle adjustment of every tile pose), and use the user's tape only as a scale and sanity check.** Why:

1. Hand placement is hopeless at the needed level: gluing a 90 x 180 mm tile by hand is good to a few mm and a degree or two (the sim uses 4 mm and 0.7 degrees, which `nominal` mapping then shows as 3 to 9 mm of platform error at the far stop), and a tape reads a corner of a printed tile to about 0.5 to 1 mm. The measuring is worse than the camera.
2. The cameras see the corners at about 0.1 px (0.07 mm) per corner; the tape cannot.
3. The adjustment needs no placement accuracy at all: glue the tiles anywhere in their strips, then measure them with the cameras. The result also absorbs the table's own warp and the real print scale.
4. It uses what the robot already carries (the platform's four cameras plus any handheld camera).

**Procedure** (about 30 minutes, `build_map` in `src/robot/charuco_localizer.py`):

1. Calibrate each camera's intrinsics and lens distortion with the 7x5 board of `calib_charuco.py`; calibrate the stereo pairs after mounting (option C). Distortion is applied to the corners before the solve (`Cam.dist`).
2. Glue all tiles; measure and record the print scale of each sheet (section 2).
3. **Platform pass:** drive the platform down the rail in about 10 steps of 200 mm, a still from all 4 cameras at each (arm parked, 2 s settle). Add small deliberate wobble if you can (jog the carriage one step further, back).
4. **Cross-row link:** the two pairs look in opposite directions and never see a common tile. Take 6 to 10 stills with a **handheld phone or the wrist camera at 1 to 1.2 m, looking straight down, at several x** so each image holds tiles of both rows. The sim needs 7 such views to keep the table-length drift under 1 mm (3 views gave 3 to 9 mm of drift at the far end: the narrow tiles constrain yaw poorly, and the long views fix it).
5. Run `build_map(shots, TileMap.nominal())`. It solves 6 DOF per shot and (x, y, z, yaw) per tile (tiles lie flat), holding the first tile at its nominal pose (**the table frame is defined by that tile**; to tie it to the table edges, apply one transform from two tape distances). It prints the reprojection RMS (expect 0.3 to 0.6 px; above 1 px: a tile has lifted or a print is wrong).
6. **Tape check, 3 distances** (steel tape or a long straightedge, corner to corner of the printed squares): along the +y row (N1a corner 0 to N3b corner 9, about 1.3 m), the same in the -y row, and one diagonal across the rail (N1a to S3b, about 1.5 m). `scale_check` returns map mm, tape mm and the ratio per distance. Agreement within 0.1 % (1.3 mm at 1.3 m, the tape's own error) is a pass; a mean ratio off 1 by more than that means the print scale is wrong, and `rescale_map` applies it.
7. Save with `TileMap.save`; the runtime loads it. **Remap** after anyone bumps the table, replaces a tile or moves the boards' stops.

**Expected accuracy (my estimate, from the sim; real numbers need the robot):**

| quantity | sim result | what I expect on the real table |
|---|---|---|
| tile position after mapping, relative to each other | 0.6 mm mean, 0.9 mm max (13 shots + 7 overview, 12 tiles, 4 mm / 0.7 deg of glue error, 0.3 px rms) | 0.5 to 1 mm: add lens-model residual (0.1 to 0.2 px is about 0.15 mm), print scale and glue-bubble error |
| platform x, y at a stop | 0.3 to 1.2 mm with the BA map; up to 4 mm and 9 mrad at the far stop with the nominal map | 0.5 to 1 mm, worst at the end stops |
| platform yaw | about 1 mrad | 1 to 2 mrad |
| reported covariance | measurement noise only (0.02 to 0.06 mm) plus a 0.5 mm map floor | trust the floor, not the 0.03 mm |

The reasoning: corners are located to about 0.1 to 0.2 px; at 1 to 1.4 px/mm that is 0.1 to 0.2 mm per corner; a tile's yaw comes from a 90 x 180 mm lever (about 1 to 2 mrad per view), so the long handheld views, which see a 2 m span, are what pin the tile-to-tile orientation. The tape fixes the scale to about 0.05 %.

## 4. How the robot localises at every stop

1. The belt gives x only roughly (`Carriage.x_mm`); it is the prior, not the answer.
2. At the stop: park the arm, wait 2 s, grab a still from each platform camera.
3. `CharucoTableLocalizer(tile_map, rig).platform_pose(frames)` returns railctl's `PlatformPose(x_mm, y_mm, yaw_rad, cov)` (protocol in `table_localizer.py`, #481) in the table frame, fitted from every visible tile corner of all cameras at once; it raises `LocalizationError` below 8 corners (hold the rail and re-grab).
4. The rail controller closes the loop: `move_to(x_target)` repeats until the vision x is within tolerance (the servo's own count is the fast inner loop).
5. `board_pose("N2")` returns the chess board's pose in the same frame; the nominal pose is a placeholder, and the **per-game detection of a plopped board** composes the platform pose with the camera's board detection (#429). The arm's base-to-board transform for the planner is `inv(platform_pose) @ board_pose`.

## 5. Interface for `railctl`

```
loc = CharucoTableLocalizer(TileMap.load("table_map.json"), default_rig())   # rig: {cam: Cam(K, T_plat_cam, dist)}
pose = loc.platform_pose(frames)    # PlatformPose(x_mm, y_mm, yaw_rad, cov 3x3); frames {cam: gray image}
T_table_board = loc.board_pose("N2")                      # 4x4
tm, rep = build_map(shots, TileMap.nominal())             # mapping; scale_check(tm, tape_pairs)
```

Signatures match the request; additions: optional `plat_z` and `prior` on `platform_pose`, `map_sigma_mm` on the constructor. The table frame has the origin at the table corner (x along the 8 ft side, rail line y = 609.6 mm), platform frame at the platform centre at table height.

## 6. NOT done

- Real cameras, real prints, real table: no run on hardware. #400 needs: end-stop error, print-scale measurements, lens calibration residual, tile flatness on OSB.
- Renderer is a homography textured-plane renderer (`sim_table_render.py`), not the MuJoCo scene (MuJoCo is not in this environment and `ik_chess` does not model the table markers).
- Side-table tiles: wrist pose tested with an exact map, but T1/T2 are not run through `build_map` (their position is not fixed); wrist occlusion by the arm's own links is not rendered.
- Arm occlusion uses box silhouettes at guessed poses, not the real arm sweeps.
- `board_pose` returns nominal poses; per-game board detection is #429.
- Moving-platform localisation (rolling shutter): out of scope, stills only.
- Prices are search-snippet prices, not checked live; matte laminate not priced.
