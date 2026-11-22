# Subproject: piece recognition

**Goal:** from the robot's cameras, know what stands on each of the 64 squares (empty, or which piece of which
colour), reliably enough to play a whole game without a person correcting the robot.

**Status (2026-11-22):** the synthetic-data pipeline below is SUPERSEDED (user scrapped synthetic data); work is now a real-data-only calibrated walk-up reader, PR #173, `src/pieces/reader2/`. Historical: a first synthetic-data pipeline was measured zero-shot on real photos (section below). Owner: TBD. Tracking issue and task list:
[#9](https://github.com/flhkl1/chess-bot/issues/9). Issues carry the `piece-recognition` label.

## SUPERSEDED: Synthetic-data pipeline (built 2026-11-09, `src/pieces/`)

> **SUPERSEDED 2026-11-22.** The user scrapped synthetic data (renders, TripoSR meshes, synthetic-only training).
> New direction: **real photos only**, a reader that can "walk up to any board and figure it out" with no legality or
> game-state priors, calibrated per-square probabilities, the wrist camera as a probe, measured on held-out real images
> (our rig in bad lighting, random and illegal positions). See issue #9 and PR `percep-model`. The text below is kept as a
> record of what was built and measured; do not build on it.

Goal of this part: recognise ANY board and ANY piece set (any colours, any shapes) without training on real photos of
it. Research notes with links: [survey.md](survey.md). Measured numbers: `RESULTS.md` entries of 2026-11-09/10.

### What we chose and why
| Stage | Choice | Why |
|---|---|---|
| 3D pieces | **Procedural**: lathe-revolved profiles (pawn, rook, bishop, queen, king; randomised per image) and an extruded horse-head silhouette on a lathe base (knight) | Nearly all pieces are rotationally symmetric, so a revolved profile is cheap, exact and fully randomisable. Image-to-3D was **not run**: SAM 3D Objects needs 32 GB, TRELLIS 16 GB (survey), so it would need a remote GPU, and the result would still be one mesh per photo. It is only worth it for the knight (issue filed). |
| Renderer | **Blender 4.2 Cycles** (portable tarball in `data/pieces/dl/`, no pip install), OptiX on the 4060, 16 samples + OptiX denoise, ~1 s per frame per process | Real lighting, shadows, glossy/metal/glass/wood materials. 4 processes in parallel give ~3 frames/s. |
| Randomisation | Board colours/pair contrast, frame width, thickness, photo-textured grain (Poly Haven CC0); piece colours (40% light-vs-dark, 60% arbitrary hue pairs e.g. orange/teal), 6 materials; 45 HDRIs + 0-3 point/area/spot lights; camera from 18 deg elevation to straight down, 35-90 deg field of view, any azimuth, roll; human/robot arm occluders; positions = real mid-game FENs from lichess PGNs (CC0) plus 4% start position and 6% random scatter | The brief. |
| Train-time augmentation (`data.py`) | radial lens distortion (+ off-centre principal point), blur/motion blur, low-res round trip, noise, JPEG 25-95, exposure/white balance/vignette/shadow gradients, simulated board-detector error on the crop | Done in the dataloader, not in Blender, so the labels stay exact (distortion applied to image with `cv2.undistortPoints`, to points with the forward model). |
| Labels | 81 grid intersections + 4 corners (projected with the camera matrices), per-square type and side, per-piece boxes, occluder mask | Verified by overlay (`overlay.py`) on renders before bulk rendering. |
| (a) Board finder | **BoardNet**: ResNet-18 + FPN-style decoder, two heatmaps (all 81 grid intersections, 4 outer corners) at 1/4 resolution. Inference picks the best 4-subset of corner peaks by how many lattice points land on grid peaks, then refits the homography with RANSAC (`infer.fit_board`) | Heatmaps survive covered corners better than regressing 4 numbers. Unordered corners: which corner is a1 is NOT predicted (see below). |
| (b) Square classifier | **SquareNet**: board rectified to a canonical top-down canvas (with 2.7 squares of headroom because tall pieces lean far in real photos), ResNet-18 trunk over the whole board, ROI-align per square (square + 2.4 squares up + 0.9 each side), heads: type (empty/P/N/B/R/Q/K), side embedding, luminance, covered-by-arm | Each square sees its neighbours and the leaning piece. |

### How "side" works with arbitrary colours
Nothing is hard-coded white/black. The network learns an 8-d **side embedding** per square with a pairwise loss (same side close,
different side far), so it only has to say "these two pieces belong together". At board level: **2-means** on the embeddings of the
occupied squares gives two clusters. Which cluster is White is decided outside the network:
1. `start` rule (what the robot will use): the cluster nearer rank 1 (known from the fixed camera / starting position);
2. `lum` rule (single image, works for light-vs-dark sets such as ChessReD): the cluster with the higher predicted piece luminance;
3. `oracle`: best of the two assignments per board (upper bound).
On ChessReD all three agree to within 0.03 points, and 5 of 4,994 right-type squares got the wrong side.

Board orientation (which corner is a1) is **not** predicted either: with arbitrary colours a bare position is 4-fold ambiguous, so
it comes from the fixed camera or the game state. The canvas is built so its top edge is the board edge highest in the image, and
`data.canvas_perm` maps canvas cells to squares for each of the 4 possibilities. In the evaluation the a1 corner comes from the labels.

### Real-image results (zero-shot: no real image was used for training or tuning)
Test: ChessReD2K official test split (3 games, 306 photos), same as the real-trained baselines. Full tables in `RESULTS.md`.

| | occupancy | piece type | type + side (13 classes) | boards all-64 right |
|---|---|---|---|---|
| real-trained ResNet-18 baseline (RESULTS.md) | 99.97% | | 99.50% | 79.4% |
| **synthetic-only, v2, ground-truth corners** | 99.57% | 93.05% | 93.02% | 0.3% (4.5 wrong squares per board) |
| synthetic-only, v2, **detected** corners | 99.02% | 92.62% | 92.58% | 0.3% (4.7 wrong) |

Board detection (all 2,078 annotated ChessReD2K photos, success = every corner within 0.1 square, up to a 4-fold rotation):
66.8% within 0.1 sq, 87.8% within 0.25 sq, 100% found, median error 0.08 square (13 px of 3072); the classical detector scored 65.3%
on a 600-image subset (and counted a 90 deg error as a failure, so ours is the more lenient scoring; on the same 600: 67.5%).
Speed: 39 ms for a full board read on the laptop GPU (board detection + rectify + 64 squares).

**Reading the numbers honestly:** synthetic training already gives sides (99.9%) and occupancy (99.6%) on real boards and pieces it never
saw, and the detected-corner pipeline loses little against ground-truth corners. It does not yet give reliable piece TYPE:
queens (recall 0.59) and kings (0.48) are mostly called bishop/queen, knights 0.72, bishops 0.77. So **no board is fully right** and the
real-trained baseline is far ahead. Widening the crop headroom (v1 -> v2) helped (92.1 -> 93.0%) but did not fix it, so the
procedural king/queen/bishop shapes are probably still too unlike real Staunton sets (a hypothesis, untested; issue filed).

### Real photos -> 3D -> renders (added 2026-11-13) and the piece-source experiment
The user's original pipeline was run for real: **open-licence photos of single chess pieces -> TripoSR (image-to-3D) -> normalised
geometry-only meshes -> the Blender renderer (random colours, materials, lights, cameras) -> SquareNet**, next to two controls.
- **Photos:** 48 crops from Wikimedia Commons (CC0 / CC BY / CC BY-SA, listed with author, licence and page URL in
  [photo_manifest.json](photo_manifest.json); found with `src/pieces/commons_search.py`). ChessReD images were never used for this.
- **Image-to-3D:** [TripoSR](https://github.com/VAST-AI-Research/TripoSR) (MIT; weights `stabilityai/TripoSR`, ungated), run on the 8 GB
  laptop GPU in its own `uv` venv (`data/pieces/tripo/`). marching cubes is a
  skimage CPU shim (`src/pieces/torchmcubes_shim.py`); background removal by rembg. The real `torchmcubes` was tried once
  and failed to build: with `--no-build-isolation` CMake stopped with "Compiling the CUDA compiler identification source file
  CMakeCUDACompilerId.cu failed. Compiler: /usr/local/cuda-12/bin/nvcc" (nvcc 12.8); with build isolation it stops earlier
  ("torchmcubes must be built against an installed PyTorch"). I did not debug this further. Setup: `src/pieces/setup_tripo.sh`. About 10-25 s per piece.
  `src/pieces/tripo_batch.py` -> `normalise_meshes.py` (z up, base at 0, height 1, straightened, vertex colours dropped).
- **Quality gate** (a manual look at turntable sheets, [mesh_gate.json](mesh_gate.json) lists each rejection and why): 30 of 48 meshes
  accepted. This is BELOW the target of 10 distinct sets and 60 meshes: the 30 come from 14 set ids, which are only about 11 physical
  sets or objects (the 4 knight sets and 3 bishop sets are two photos of what look like the same 4 physical sets), 2 of them complete
  (plastic Staunton, Sheesham), and 6 photographers or institutions. Post-hoc, when viewing the approved-only sheets after the
  experiment, `plastic_staunton_N0` turned out garbled (a gate miss) and `bishopset1_B0` has a distorted mitre; they were not removed
  and nothing was retrained. Rejected: all 6 pieces from a steep top-down photo (squashed bulbs), crops contaminated by neighbouring pieces, holes in
  the base, several museum pieces that fused into blobs. Thin features are weak in the accepted meshes too: rook crenellations,
  the king's cross and the bishop's slit come out as soft blobs (TripoSR output, not fixed by any other method). Only 3 pawns survived.
- **Real Staunton models** (for #11; `src/pieces/fetch_staunton.py` re-downloads them and checks md5/sha256): Poly Haven `chess_set` (CC0) and Khronos glTF-Sample-Assets `ABeautifulGame` (CC BY 4.0, by
  Moeen Sayed and Mujtaba Sayed / ASWF, glTF conversion Ed Mackey), extracted by `src/pieces/extract_staunton.py`.
- **Renderer:** `blender_render.py --piece_source {procedural,staunton,tripo,both} --meshlib name=dir`; one set per image, missing
  types filled from other sets of the pool, 15% mixed; boxes use the real mesh bounds (checked with `overlay.py`).
- **Result:** see RESULTS.md (2026-11-13). Per square on ChessReD2K test with ground-truth corners: procedural 93.8%, Staunton
  meshes 96.5%, TripoSR meshes 96.6% (A2 - A1 = +0.10 points, CI -0.17..+0.37); all-64 boards 2.3% / 12.7% / 15.4%.
  ChessReD2K test is NOT piece-diverse: one image from each of the 20 annotated games (checked by eye) shows the same printed board
  and the same black/cream plastic Staunton-style set in all of them. A1's gain therefore partly means "matches the test set", and
  A2's pool contains Staunton-style plastic and wooden pieces too, so "any pieces" is not tested here. No second per-square-labelled
  real set with different pieces and a usable licence was found. Meshes and photos are not in git (data/pieces/); rebuild with
  `setup_tripo.sh`, `fetch_photos.py`, `tripo_batch.py`, `normalise_meshes.py`.

### Licences of what the experiment used
- TripoSR code and weights: MIT. Blender: GPL (tool only). Poly Haven models/HDRIs/textures: CC0. Khronos ABeautifulGame: CC BY 4.0
  (attribution above).
- Photos behind the accepted TripoSR meshes (Wikimedia Commons; full list with URLs in photo_manifest.json): Michael Maggs
  (CC BY-SA 2.5), Biologist-One (CC BY-SA 4.0), Bubba73 (CC BY-SA 4.0), Alan Light (CC BY-SA 3.0), Ygrek (CC BY 2.5), three Metropolitan
  Museum of Art open-access photos (CC0). We use the reconstructed geometry only to render training images and do not redistribute
  photos or meshes; if meshes are ever shared, treat them as adaptations under the photos' (share-alike) terms.
- ChessReD (test set only): CC BY-NC-SA 4.0.

### What was cut or not done
- Image-to-3D: TripoSR was run (see above). SAM 3D Objects (32 GB), TRELLIS (16 GB), Hunyuan3D (licence) and SF3D (gated) were not.
- Only 4,803 renders and 8 (board) / 12 (squares) epochs, because of one shared laptop. Full recipe would be ~50k renders.
- No printed board border/letters/centre fold on synthetic boards: ChessReD's printed border causes ~0.5 square outward corner errors on ~10% of photos.
- No calibrated confidence for the board finder (peak height and matched-lattice count are the same on good and bad fits).
- The robot camera (Kripner's frames) and a real arm in view are untested. "Covered by arm" is measured on synthetic validation only (99.6% head accuracy).
- Not done: move reader, adaptation from two photos of the starting position (chesscog-style), knocked-over pieces.

### How to run
```
# 0. tools/data (in data/pieces, gitignored): Blender 4.2 portable, Poly Haven assets, lichess PGN -> fens.txt, ChessReD2K in data/chessred
PY=/home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python        # or any env with torch, torchvision, cv2, python-chess
$PY src/pieces/make_fens.py --pgn data/pieces/pgn/games.pgn --out data/pieces/fens.txt --n 30000
# 1. render (run 4 in parallel with different --start/--out); ~1 s per frame per process
data/pieces/dl/blender-4.2.3-linux-x64/blender -b -P src/pieces/blender_render.py -- --fens data/pieces/fens.txt \
    --out data/pieces/synth/part0 --assets data/pieces/assets --start 0 --n 3000 --seed 7 --samples 16
$PY src/pieces/overlay.py data/pieces/synth/part0 --n 12          # check labels by eye
# 2. train (about 1 h each on the laptop)
P=data/pieces/synth; R="$P/part0 $P/part1 $P/part2 $P/part3"
$PY src/pieces/train_board.py   --roots $R --out results/pieces/board --epochs 8
$PY src/pieces/train_squares.py --roots $R --out results/pieces/squares_v2 --epochs 12
# 3. zero-shot evaluation on real photos (2.7-4 min)
$PY src/pieces/eval_chessred.py --board results/pieces/board/board.pt --squares results/pieces/squares_v2/squares.pt --out results/pieces/eval_v2
$PY src/pieces/confusion.py data/chessred results/pieces/eval_v2/preds.pkl gt
```
Weights (`*.pt`) are not in git. The ChessReD images are CC BY-NC-SA 4.0 and are never committed.
Licences of what we used: Poly Haven CC0, lichess database CC0, Blender GPL (tool only), ChessReD CC BY-NC-SA 4.0.

## Why it is its own subproject

- **Full chess depends on it.** It reads the human's move ([#7](https://github.com/flhkl1/chess-bot/issues/7)),
  checks that the robot's own move landed, and finds pieces to pick up ([#6](https://github.com/flhkl1/chess-bot/issues/6)).
  Later it also notices knocked-over or off-centre pieces and rebuilds a messed-up position.
- **It is the core computer-vision part of the project** (CS180).
- **It doesn't need the arm.** It can be built and tested on photos and recordings while the arm work goes on.

## What we already have

Numbers from `RESULTS.md`:

| Piece | Code | Result |
|---|---|---|
| Board detector (classical grid fit) | `src/board/` | Synthetic: 96% within 3 mm. Real phone photos (ChessReD2K): 86.5% when it reports confidence. Kripner's raw fisheye overhead frames: confident on 69.5% (not undistorted yet). |
| Occupancy CNN (ResNet-18, trained on ChessReD2K) | `src/classifier/` | 3 unseen games: 99.97% of squares, 98.0% of boards fully right. |
| 13-class piece CNN (same data) | `src/classifier/` | 99.50% of squares, 79.4% of boards fully right (0.32 wrong squares per board). Weakest: knights, bishops, black queen. |
| Transfer to a robot camera (Kripner's frames) | `src/eval/kripner_king_check.py` | The king's square is the most-occupied square 78% of the time, but it is only called occupied 52.5%: a domain gap (wooden board, small king, raw fisheye). |
| Camera calibration and undistortion to the simulator's camera | `src/robot/calib_charuco.py` (PR #1) | Our cameras' undistorted frames match the camera the checkpoint was trained with. |

The trained classifier weights are not in git (`*.pt` is ignored); they are on Jack's Mac.

## How others did it

- **Kripner's chess robot** ([blog](https://www.kripner.com/posts/chess-robot)):
  - **Model:** a ~30k-parameter CNN on each square, from the overhead camera. Input: a 48×48 crop of the square
    plus some area around it, because tall pieces lean into the square above in the image.
  - **Classes:** empty / black / white / covered by the arm. No piece type.
  - **Reading a move:** compare against the known position and keep the legal move that explains the change.
  - **Data:** about 72k crops cut from his demonstration recordings. He says it "worked very reliably" (no number).
- **chesscog:** trained on synthetic renders, then adapted to a new set from two photos of the starting position,
  reaching 99.83% of squares right (from `ideas/vla-chess/plan.md` in the vla_chess repo).
- **ChessReD's own end-to-end model:** gets only 15.26% of real phone photos fully right. Recognition "in the wild"
  is hard. A fixed overhead camera, a known starting position and the legal-move prior make our problem much easier.

## Levels, in the order to do them

| Level | Output per square | What it unlocks |
|---|---|---|
| **L1** | empty / white / black / covered by the arm | Reading the human's move (with the legal-move prior); checking the robot's move landed. Enough to play full games from the starting position. |
| **L2** | piece type and colour (13 classes) | Setting up or verifying any position; recovering after pieces are knocked or misplaced. |
| **L3** | where on the square (mm), upright or knocked over | Precise grasps of off-centre pieces; standing pieces back up; rebuilding the board. |

## Open questions (settle these early)

1. **Which cameras?** Overhead only, or a close-up look with the wrist camera when a square is uncertain?
2. **Where do labels come from?** Options:
   - **Free labels from known positions.** Every game starts from the starting position, and every move
     (python-chess) gives the next position, so recordings of games label themselves.
   - **ChessReD** for pretraining.
   - **Synthetic renders**, from Kripner's simulator or Isaac Sim.
3. **Our pieces.** Our Amazon set ([#5](https://github.com/flhkl1/chess-bot/issues/5)) or Kripner's orange and teal
   ones? L1 needs piece colours that stand out from both kinds of squares.
4. **Pieces overlapping squares.** In a slanted view, a tall piece covers part of the square behind it. Which way
   to extend the crops depends on the camera: toward rank 1 for Kripner's camera (`RESULTS.md`, king check).
5. **The arm in the way.** Classify "covered" and look again after the arm moves away, or classify through it?
6. **Board grid.** Detect the board in every frame, or use a fixed grid calibrated once while the board doesn't
   move (the chess-bot moved-board work, `src/board/`, covers a board that does)?
7. **Speed.** A full read of the board should take well under a second on the laptop.

## First tasks

The checklist in [#9](https://github.com/flhkl1/chess-bot/issues/9) tracks these.

1. **A test set from our camera.** About 20 undistorted overhead frames of our board, each with its position
   written down as a FEN: the starting position, a few mid-game positions, and some with the arm in view.
   Needs the overhead camera calibrated (README step 4b in PR #1).
2. **Baseline.** Run the existing board detector and the ChessReD CNNs on that test set and report per-square
   accuracy. This shows how big the domain gap is on our camera.
3. **Crops for our camera.** Decide between detecting the board and a fixed grid; choose crop size and headroom.
4. **L1 classifier** in Kripner's style. Train on crops labelled automatically from known positions (record a
   few games), starting from ChessReD weights.
5. **Move reader.** Combine per-square probabilities with python-chess's legal moves to find the most likely
   move. Measure it over 200 real moves, then plug it into `src/game/play_chess.py` in place of typing
   ([#7](https://github.com/flhkl1/chess-bot/issues/7)).
6. **L2:** piece types, adapting to our set from photos of the starting position (chesscog-style).

## How to measure

Measure on games held out from training: never test on a game that was trained on. Report:
- **squares:** share of squares right;
- **boards:** share of frames with all 64 squares right;
- **moves:** share of moves read right, with the legal-move prior;
- **speed:** time for one full read.

## Where things go

| What | Where |
|---|---|
| Code for this subproject | `src/pieces/` (new), reusing `src/board/` and `src/classifier/` |
| Recorded frames and labels | `data/pieces/<session>/` (not in git), one PNG plus one JSON per frame (`{"fen": ..., "covered": [squares]}`); share sessions on the team Drive |
| Results | new entries in `RESULTS.md`, as for every experiment |

## Real photos from many angles (phase 1 of the real-photo direction, 2026-11-14)
New direction: train on real photos only and test across camera angles (no renders, no synthetic-pretrained weights).
Plan and checklist: the tracking issue for branch `real-photo-views`. Camera angles of the ChessReD2K photos come from their
labelled corners (`src/pieces/real/angles_chessred.py`; histograms `results/pieces/real/angle_hist.png`; elevation 15-72 deg,
median 39, nothing near overhead). Baselines and leave-angles-out runs: RESULTS.md (2026-11-14). View-synthesis survey and the
generated-view samples: [survey_views.md](survey_views.md). Code: `src/pieces/real/`.

### Capture protocol for your own multi-angle test set (Amazon board and pieces)
Goal: a small real test set with known positions and many angles, so failure angles can be read off.
1. **Three positions** (set them up exactly; FENs are checked with python-chess and built into the labelling tool):
   - **P1**, the start position: `rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR`.
   - **P2**, an opening with castling (no captures): 1.e4 e5 2.Nf3 Nc6 3.Bb5 a6 4.Ba4 Nf6 5.O-O Be7 ->
     `r1bqk2r/1pppbppp/p1n2n2/4p3/B3P3/5N2/PPPP1PPP/RNBQ1RK1`.
   - **P3**, a middlegame with captures (both queens still on, one white and one black piece of every other type present):
     1.e4 d5 2.exd5 Qxd5 3.Nc3 Qa5 4.d4 c6 5.Nf3 Bg4 6.h3 Bxf3 7.Qxf3 e6 8.Bd2 Nf6 9.O-O-O Bb4 ->
     `rn2k2r/pp3ppp/2p1pn2/q7/1b1P4/2N2Q1P/PPPB1PP1/2KR1B1R`.
2. **Per position take 49 photos:** camera elevation about **15, 30, 45, 60, 75 deg** (angle between the line of sight and the
   table; a protractor app or a stack of books of known height works) at **8 directions** around the board (direction 0 = behind
   White, 1 = 45 deg clockwise seen from above, ... 7), plus **1 straight overhead**. 49 x 3 = 147 photos.
3. **Rules:** phone at 1x zoom (no ultra-wide or telephoto), whole board and its frame in the picture, board roughly centred, about 2 to
   3 board widths away (like ChessReD), no flash, normal room light, do not move the board or the pieces within a position, keep the
   phone's default orientation (landscape or portrait, either, but consistent). Write down the real elevation if you can measure it;
   the angle estimator will recompute it from the corners anyway.
4. **File names:** `P<position>_e<elevation>_d<direction>.jpg`, overhead as `P1_e90.jpg`. Put them in `data/pieces/user_photos/`.
5. **Labelling:** `python src/pieces/real/label_tool.py --photos data/pieces/user_photos --out data/pieces/user_photos/labels.json
   --board <BoardNet checkpoint>`, open http://127.0.0.1:8765, drag the 4 suggested points onto the 4 outer corners of the 8x8 grid
   (a1, h1, h8, a8; press R to rotate which point is a1), Enter to save. The FEN comes from the file name, once per position.
   Not yet tried on real user photos (none exist yet).

### Phase 2 proposal (not started): can generated views stand in for real angles?
All arms train from ImageNet on real photos (+ generated views of those same TRAIN photos), never on renders. Each arm is evaluated once on the
real test photos per angle bin (elevation 10 deg bins, azimuth 45 deg bins) and, as the main test, on the leave-angles-out sets: the LAO-elev
version of an arm trains on photos < 45 deg **plus generated views toward >= 45 deg** and is tested on real test photos >= 45 deg (67; 39 at >= 48),
the LAO-az version trains on White-half photos plus generated Black-half views and is tested on real Black-half photos (149). The user's own
multi-angle photos (protocol above) are an extra test when they exist.
| Arm | Extra training data | Generated-view budget | Rough time |
|---|---|---|---|
| R0 real only (= BASE / the two LAO baselines, done) | none | 0 | done |
| R1 + homography views | 6 views per train photo (elevation +-10..25 deg, azimuth +-30..60 deg), exact labels, skewed pieces | 8.6k views (LAO: only toward the held-out range) | views about 15 min on CPU; training about 1-2 h per run |
| R2 + depth reprojection | 3 views per photo, first fixing the pose problem seen on 2 of 10 photos (orthonormalise R / solve f) and filtering views with the corner-agreement check | 4.3k views | about 5 s per view = about 6 h of generation, then a normal training run |
| R3 + generative (ViewCrafter_25_512, Colab A100) | 4 clips per photo for about 200 photos; every 4th frame, only frames passing the corner-agreement check | about 800 clips x 50 s = about 11 h of A100 time, about 4.8k candidate views before filtering | depends on the Colab Pro compute-unit budget; first confirm on the phase-1 sample clips that frames follow the camera |
Decisions needed from the user: Colab compute budget for R3 (and whether the DUSt3R weights' non-commercial licence is acceptable for course use), and whether the user's own photos arrive before phase 2 starts.
Order: R1 first (cheapest, shows whether any view augmentation helps on the LAO tests), then R2, then R3 only if the Colab sample clips pass the label check.

## Results & presentation (index)

Later pieces of this subproject, newest work first. Numbers are in [RESULTS.md](../../RESULTS.md); all decks are listed in [docs/PRESENTATIONS.md](../../docs/PRESENTATIONS.md).

| Part | Issue / PR | Deck (local-only unless noted) | Code |
|---|---|---|---|
| Real photos, stress tests, multiset ViT | [#9](https://github.com/flhkl1/chess-bot/issues/9), [#16](https://github.com/flhkl1/chess-bot/issues/16); PR #10, #17 | `results/pieces/real/stress/feh/` (19), `results/pieces/real/multiset/feh/` (14) | `src/pieces/real/`, `src/pieces/multiset/` |
| Overhead / Kripner king test | [#13](https://github.com/flhkl1/chess-bot/issues/13); PR #18 | `results/pieces/real/overhead/feh/` (10) | `src/pieces/overhead/` |
| Rules layer (read the move) | [#7](https://github.com/flhkl1/chess-bot/issues/7) | `results/pieces/real/rules/feh/` (6) | `src/pieces/rules/` |
| Wrist probe and uncertainty | [#21](https://github.com/flhkl1/chess-bot/issues/21); PR #25 | committed: [results/pieces/probe/feh/](../../results/pieces/probe/feh/) | [src/pieces/probe/README.md](../../src/pieces/probe/README.md) |
| Camera placement | [#20](https://github.com/flhkl1/chess-bot/issues/20); PR #23 | committed: [results/pieces/camera/feh/](../../results/pieces/camera/feh/) | [src/pieces/camera/README.md](../../src/pieces/camera/README.md) |
| Dataset | [#22](https://github.com/flhkl1/chess-bot/issues/22); PR #26 | none | [dataset/README.md](../../dataset/README.md) |
| In progress: YOLO (PR #19), F run (PR #24), harvest (PRs #29, #42) | [#27](https://github.com/flhkl1/chess-bot/issues/27) | see PRESENTATIONS.md | branches `yolo`, `f-run`, `harvest`, `harvest-scale` |

Project index: [README](../../README.md#subprojects).
