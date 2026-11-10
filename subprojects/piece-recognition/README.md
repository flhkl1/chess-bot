# Subproject: piece recognition

**Goal:** from the robot's cameras, know what stands on each of the 64 squares (empty, or which piece of which
colour), reliably enough to play a whole game without a person correcting the robot.

**Status:** open, nothing built for it yet. Owner: TBD. Tracking issue and task list:
[#9](https://github.com/flhkl1/chess-bot/issues/9). Issues carry the `piece-recognition` label.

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
