# Wrist closed loop

The wrist camera measures where the gripper really is over the board, and the arm corrects itself on the way down to a
piece and on the way down to its target square. The planner still does the large moves. The loop only translates the
TCP by a few millimetres at a time.

**Status (2026-12-09):**
- **12-06:** first real-arm runs, one pawn, 42 mm squares. 4 of 17 attempts were complete pick-and-places; see
  [Real arm, 2026-12-06](#real-arm-2026-12-06).
- **12-08:** Jack and his agent ran the loop on the arm: 31 single moves, then games against Stockfish with the loop playing
  Black. The last game was paused at move 14; see [Games against Stockfish](#on-the-arm-2026-12-08-games-against-stockfish).
- **Speed:** a move takes 75-93 s. Where that time goes and what to change is in
  [Speed](#speed-where-a-moves-time-goes-2026-12-09).
- **What this side built** (the loop, two vision models, proposals the team took up):
  [What this side built](#what-this-side-built).

| File | What it is |
|---|---|
| `controller.py` | the loop itself (`WristServo`); the same code drives the simulation and the real arm |
| `perceive.py` | camera pose from the board's inner corners (`src/board/corners`), piece position from PiecePose |
| `real_world.py` | the long-arm runner (`ik_chess/real`) as the loop's "world", with its own safety limits |
| `run_real.py` | the command for the real arm: `dry`, `check`, `pick` |
| `play_loop.py` | a whole game with the loop: `dry`, `play` (2026-12-08; run on the arm that evening, see below) |
| `rig/` | the launchers used on the robot PC on 2026-12-06 (`go.sh FROM TO NAME`), `game.sh` for a whole game, a run summary and an offline replay of first looks |
| `sim_pick.py` and the rest | the simulation benchmark (Blender renders + MuJoCo contact) and its figures |

This branch is `jack/long-arm-bringup` (up to 0b493a1d, 12-05 22:53, the runner the real runs of 2026-12-06 used) plus new files only: `src/closed_loop/`, `src/board/corners/`,
`src/board/lattice.py` and two checksum files. Nothing in `ik_chess/` or `calib/` is changed, so it merges into a newer
runner without conflicts.

The code the 12-08 games ran with (Jack's agent's edits on the robot PC, on top of 67366e1b) is on
`jack/closed-loop-game-1208` (c50925d3). It is not merged into this branch yet.

## What this side built

**The wrist closed loop** (this folder).
- The wrist camera finds the board's lattice and the piece, and the arm corrects itself in steps of a few millimetres on
  the way down to the piece and on the way down to the target square.
- The same controller drives the simulation benchmark and the real arm. The real-arm side reuses Jack's long-arm runner
  (`ik_chess/real`) for the large moves and for safety.
- `play_loop.py` plays a whole game with it.

**Board-corner model v1** (`src/board/corners/`, release `board-corners-v1`).
- It finds the board's inner corners in a wrist or overhead frame; the loop gets the camera's pose relative to the board
  from them.
- Network: a YOLO11s backbone initialised from Ultralytics' COCO-pretrained `yolo11s-pose.pt`, plus a new heatmap and
  offset decoder (5.97 M parameters). Not trained from scratch.
- Data: synthetic wrist renders (Blender), plus 13,551 web photos with corner labels (tournament broadcasts, ChessReD2K,
  samryan18), plus 218 frames from our own arm's hover run of 12-03, labelled by the classical lattice finder.
- Corner F1: real photos 0.95 (classical finder 0.89), synthetic 0.91. On the robot's hover test it is 0.97 at 0.25 px,
  but that test has the same board and hover squares as its training frames, so it is an easy test.

**PiecePose v1** (`src/pieces/yolo/canon/`, release `piecepose-v1`).
- It detects 12 piece classes with 2 keypoints per piece (base centre, top) on a board crop. It is the loop's piece
  reader, and also the runner's overhead reader (`ik_chess/real/piecepose.py`).
- Fine-tuned from Ultralytics' COCO-pretrained `yolo11s-pose.pt` in two stages, not trained from scratch:
  1. 23,000 synthetic images only, 20 epochs.
  2. About 20,000 synthetic images plus 7,221 real web images (about 3:1), 15 epochs. The real images' labels come from
     each frame's known position (its FEN), with the boxes and keypoints from the stage-1 model.
- Pieces read right on the old rig's overhead frames: 33 % with the earlier model (v0), 97 % with v1. These frames were
  looked at during development, so they are development numbers, not test numbers.

**The simulation benchmark** (`sim_pick.py` and the rest): see [Simulation results](#simulation-results).

**Proposals the team took up** (built by Andrew's agents, all off by default):
- Overhead tone correction from the board's known empty squares, for the evening light: #603, draft PR #604.
- A repeatable wrist camera calibration with a check at session start: #602, work in progress.
- IK-only small moves and faster planners for the loop: #598 (PR #601).

**Analysis:** [why the back rank goes to the open loop](#why-the-back-rank-goes-to-the-open-loop) and
[where a move's time goes](#speed-where-a-moves-time-goes-2026-12-09).

## Weights

Two files, not in git (checksums in `weights/*/SHA256SUMS.txt`), each in the pre-release of the same name:

```
gh release download board-corners-v1 -R flhkl1/chess-bot -D weights/board-corners-v1/
gh release download piecepose-v1 -R flhkl1/chess-bot -D weights/piecepose-v1/
```

- `weights/board-corners-v1/board_corners_v1.pt` (24 MB), the board-corner model;
- `weights/piecepose-v1/pose_v1_mix.pt` (20 MB), PiecePose.

Both run on a CPU: about 0.1 s per board pose and 0.25 s per piece read on a laptop i5, same results as on a GPU.
`--device auto` (the default) picks CUDA only when torch sees one.

## Running it

Use the runner's own environment, from the repo root.

**1. `dry`: no hardware.** Two forms, run both first.

```
python src/closed_loop/run_real.py dry --config calib/ik_real_long.json --ideal --radius-mm 4.5 --square e2 --to e4
python src/closed_loop/run_real.py dry --config calib/ik_real_long.json --frame WRIST_FRAME.jpg --radius-mm 4.5 --square e4
```

The first needs no weights and no frame. Every look agrees with forward kinematics, so the whole pick and place runs on
the runner's twin, and it prints each jog the planner is asked for. The second loads both models and reads one still
wrist frame. A still frame cannot follow the twin, so it ends with `loop stopped: step ... mm sideways`; that is the
expected end. Both were run this way on a PC without the robot.

**2. `check`: with the arm, no descent.**

```
python src/closed_loop/run_real.py check --config calib/ik_real_long.json --hover --go-hover --i-am-at-the-robot \
    --fen FEN --square e4
```

The runner hovers over the square with its own hover (as `hover-test` does), one wrist frame is read, and the runner
parks the arm. It prints the TCP from forward kinematics, the TCP from vision, and the difference. That difference is
what the loop would correct. If it is over about 8 mm sideways, `pick` will refuse its first step, so look at the saved
frame before going on. Without `--go-hover` the command moves nothing: it reads where the arm already is (connecting
switches the torque on and holds the arm there). `--fen` must be the board as it really stands, because the planner
keeps clear of the pieces in it.

On the twin with a wrist frame recorded on 12-03 while the real arm hovered over e4, vision and forward kinematics
were 1.3 mm apart sideways (39 corners, 1.2 px rms). That is one frame against a planned pose, not a measurement.

**3. `pick`: live, one piece.** Someone must be at the robot with a hand on the power switch, whoever types the command.

```
python src/closed_loop/run_real.py pick --config calib/ik_real_long.json --execute --i-am-at-the-robot \
    --fen FEN --square e2 --to e4 --open-deg D --close-deg C --radius-mm R
```

`--open-deg` and `--close-deg` are the jaw angles of the push grasp for this piece. `--radius-mm` is the piece's radius
at the grasp height, measured with calipers. Start with a pawn in the middle of the board with no neighbours.

## Real arm, 2026-12-06

One pawn (42 mm tall, grasped 16 mm up) on the 42 mm board, long arm, wrist camera only. 17 attempts in one night, the
code changing between them. The frames, the per-look records and the runner's recordings of all 17 are kept outside git.

| attempts | what happened |
|---|---|
| 4 | complete pick and place: e5 to e4 twice (once with the pawn set 17 mm off its square's centre on purpose), h2 to b7, b7 to e3 |
| 1 | the grasp held, the place stopped at a step limit of mine |
| 4 | the jaw closed on nothing (causes 1, 2, 3 below, and once at b7: see open problems) |
| 7 | stopped at the hover by a limit or a bug of mine (plausibility gates tuned in simulation, a crash in the frame annotation) |
| 1 | the shoulder stalled over h2 with the spring off (the runner's safety stopped it) |

From the open jaw to the release, h2 to b7 took 29 s. Where the pawn ended, by the loop's own look after the release:
6, 9, 2 and 17 mm from the square's centre. Nobody measured it independently.

What the real arm needed that the simulation did not (all behind `--decisive` or flags of their own):

1. **One orientation per pick.** Each jog used to read the tilt back from the measured joints and so adopted the last
   step's error: the tilt went from 3 to 24 deg in nine steps and one pad touched the board. Now the gripper is held
   vertical for the whole pick where the arm can (`RealWorld.hold_upright`), else turned once to a tilt with the jaw
   axis tangential (`reorient`).
2. **The jaw closes without moving the arm's goals** (`RealWorld.jaw_here`). The runner's `set_jaw_here` re-sends the
   arm joints as measured, which drops the sag feed-forward: the arm sank 8 to 10 mm toward the base while it closed.
3. **A constant correction of the grasp point**, `--tcp-bias-mm=0,5,-8` (board frame, mm). Seen at the rig: with vision
   reading 1 mm of error, the gripper stood 5 mm too near the base and the tips touched the board. The hand-eye
   transform is the nominal one and was never calibrated on this rig. Every run of the table used this number.
   The recordings show what it missed. The jaw tips can be located in the final-look frames from their own pixels,
   and they stand about 6 mm farther along the pads than the corrected grasp point (3.5 to 8.5 mm, depending on how
   high the tips are). So every pick closed with the pawn near the edge of the pads, and the miss at b7 was the one
   that slipped out. `--grasp-bias-mm=-3.9,-6.5,-8.5` is the same correction in the gripper frame, where a
   camera-to-pads error is constant, with that term added. It is `go.sh`'s default now and has NOT been run on the arm.
4. **Plans start from the last command**, not from the measured joints (`RealWorld.q_plan`). The arm rests 1 to 3 deg
   short of its goals; a plan from the measured joints resets the goals and the arm relaxes at every step.
   At a long reach the two differ by more than the runner accepts as a start (3.4 deg at e3, 3.7 at h2: the sag
   feed-forward alone). The plan then started from the measured joints, and the gripper jumped 4 to 7 mm in 0.1 s:
   once right after the release at e3 (the 17 mm placement) and once right after the grasp at h2. Now the start is
   clipped toward the last command instead. Not yet run on the arm.
5. **Fewer looks** (`--decisive`): corrections ride on the next descent instead of a move of their own, and the
   tolerance is 3 mm across the jaw, 6 mm along it. A pick is 3 or 4 looks.
6. **The first look predicts the camera with a droop model** (`--seed-gain`, `controller.droop_prior`). FK from the
   measured joints puts the camera too high, because gears and printed links bend behind the encoders: 7 mm with the
   shoulder spring on, 24 to 32 mm with it off, growing with the reach squared. On the 43 first-look frames recorded
   with the spring off, a pose came from 13 with plain FK and from all 43 with the model (in-sample: the model was
   fitted on these runs, at e5).
7. **The hover is commanded higher by the expected sag** (`--sag-mm`, at e5's reach, growing with the reach squared),
   and so are the lift after the grasp and the carry. With the spring off the hover over e5 stood 38 mm lower than
   commanded and the open jaw's pads were below the pawn's top.

**The next session:** [`rig/NEXT_RUN.md`](rig/NEXT_RUN.md) has the runs to do, in order, with what to read after each one.

Run it as it ran that night, on the robot PC (the scripts assume my folder `~/Desktop/chess/yuan-closed-loop`, which
holds a copy of `src/`, and Jack's checkout `~/Desktop/chess/chess-bot-long-arm`; `CL_SRC`, `CL_REPO`, `CL_PY` and
`CL_CFG` point `cl.sh` elsewhere):

```
src/closed_loop/rig/go.sh h2 b7 NAME dry          # twin only, 17 s
src/closed_loop/rig/go.sh h2 b7 NAME              # REAL ARM, someone at the robot
PIECE=r src/closed_loop/rig/go.sh d6 f5 NAME      # another piece type (p r n b q k; not run on the arm)
```

`go.sh` puts one piece on FROM in the FEN, takes the arm lock, and writes `out/NAME.log` and `out/NAME/`. It writes
`CL_CFG` at every run: the runner's `calib/ik_real_long.json` as it is at that moment, without the two cameras the loop
does not use. `rig/replay_first.py RUN_DIR...` runs the recorded first looks through perception again, with and without
the droop model, with no arm and no camera.

Open problems, by what they cost:

- **The far corners.** a1 was not reachable at the tilt the place inherited. A piece must be gripped at the tilt its
  destination needs, with the jaw axis tangential at both ends, or it is set down leaning. Not written.
- **Placement is 6 to 17 mm off.** With `--close-margin-mm 9` the moving jaw pushes the piece up to 9 mm along the jaw
  to the fixed pad, and the place does not know where it ended. The 17 mm case also had the jump of 4 above.
- **The grasp point along the pads.** Twice at b7 the gripper ended to the right and near, seen from the robot's side;
  once it pushed the pawn aside and closed on nothing. The recordings agree (3 above). The new correction is an
  estimate from pixels and must be confirmed on the arm. A proper calibration is to rest the tips on the board and
  read the fixed jaw's tip in the frame: it is rigid with the camera.
- **Without the shoulder spring the far ranks are out of reach.** e4 (0.50 m from the base) worked, h2 (0.60 m) stalled
  the shoulder. The numbers in 6 and 7 are for the spring off (`SAG=38 SEED=1`); with the spring on `SAG=12 SEED=0.35`.
  Both are for the calibration of that week. Since the calibration of 2026-12-07 the default is 0 (see below).
- Only a pawn was tried. The piece detector's classes are unreliable on the wooden set (a pawn read as k, b or r), so
  a piece of any class is accepted on its square.
- The twin's ideal perception returns the prediction itself. A dry run checks reach and plumbing, not the loop.

## Real arm, the night of 2026-12-06 (run from the sheet in `rig/`)

Jack's agent ran sections 1 to 4 of that night's `rig/NEXT_RUN.md` (23:24 to 23:58): one pawn, spring on,
`SAG=12 SEED=0.35`, the grasp-point correction of item 3 above, PiecePose v2 at input size 800. 16 hops over ranks 4 to 7.

| | |
|---|---|
| the jaw closed 14 times | 14 held (the jaw stopped at -2.8 to -4.2 deg, commanded -7) |
| 13 placements | the loop's own look after the release: 2.6 mm from the square's centre in the mean, 5.0 at most; by eye and ruler within about 2 mm |
| one hop | 56 to 60 s |
| 2 hops stopped by the runner | a stall on a fast transit at a long reach (not the loop's part; the runner slows down by reach since #543) |
| the place on b7 | no board pose in three looks (n4) and in two (n2): five corners at the board's edge. The pawn was released blind |
| the move home | knocked the placed pawn over once (t09): it started low. The runner's move has a floor since #539 |

Not run: the far ranks, a board with neighbours, any piece but the pawn.

## Changes of 2026-12-07 (none has run on the arm)

The rig's calibration was redone twice that day (the board under power, then a flat board top). What follows is
checked on recorded looks, in the simulation and on the runner's twin only.

1. **`SAG` and `SEED` default to 0** in `go.sh`, with `--seed-retry`: the first look starts from FK as it is and tries
   the droop model's gains, nearest first, only when FK finds no pose. On the 135 labelled looks of that day's
   calibration sweep (empty board, all ranks), FK with the new calibration puts the grasp point 3.2 mm sideways from
   where the board's corners put it (median; 5.8 at the 90th percentile, 10.0 at most) and 1.7 mm low.
2. **The look after the release goes low first and ends at the carry height** (`WristServo.post_look`). It used to go up
   and come back down to 65 mm, and the runner's move home started with parts of the gripper under its floor.
3. **A pose from 3 to 5 corners** (`Perception.prior_pose`, `--prior-corners`, `PRIOR` in `go.sh`). `--few-corners`
   slides the predicted pose onto the corners and keeps its height and orientation. At the place on b7 the height was
   4 to 5 mm off, so the corners disagreed about the slide and all five looks were refused. The new fit moves all six
   pose parameters and holds each to the prediction by how well the prediction is known (5 mm and 1.5 deg after a
   measured look, 8 mm and 2.5 deg from FK).

   | recorded looks | the slide | the new fit |
   |---|---|---|
   | the 5 looks without a pose at b7 | 0 of 5 | 5 of 5; the height it finds (4.4 to 4.7 mm above the prediction) agrees with the next look's own measurement (4.8 mm) |
   | 53 looks of that night after a measured look, cut down to 3 corners (424 trials) | a pose in 68 %, grasp point 1.3 mm from the full pose's (median; 8.2 at most) | 100 %, 1.1 mm (4.7 at most) |
   | the same, 6 corners | 82 %, 1.7 mm (8.8) | 100 %, 1.1 mm (4.2) |
   | 135 first looks from FK (new calibration), cut down to 4 corners (1620 trials) | not allowed on a first look | 96 %, 1.9 mm (9.5 at most); FK alone 3.2 mm |

   No trial of either method took a wrong lattice point. The limit of the first-look use (`PRIOR=2`): with FK pushed a
   further 30 mm along the board, 6 to 8 % of the trials took the neighbouring corners; at 25 mm, 0.1 to 0.3 %. Only the
   square-colour check stands against that, so it is off by default. In the simulation (6 picks, one of each type) the
   new fit replaced the slide in three looks and the result did not move: 6 of 6 held and placed standing.
4. **Other piece types** (`PIECE` in `go.sh`). The table of `go.sh` gives each type its height, grasp height, radius and
   jaw command. Rook, bishop, knight and king take the heights at which the runner's open-loop test of that day held
   them on the arm and set them down standing. The queen turned in the jaws in that test (held at 27.5 mm); its row
   (20 mm) is a guess.
   A grasp simulation on this set's outlines (`src/pieces/yolo/canon/set42`; 2250 trials: every height, three shapes,
   three aim errors, the 9 mm push and a 1 mm step-in, a swing at 0.3 m/s) holds every type at nearly every height
   and tilts least at low grasps. It does not reproduce the queen's turn, and the outlines come from a product picture
   that differs from the rig's pieces by several mm (the bishop's collar sits 10 mm lower on the real one). It was
   therefore not used to choose the heights.
   **The runner's own piece table (`calib/piece_profiles.json`) is the earlier, smaller set** (king 53 mm; this set's
   is 76). The loop does not read it: `go.sh` passes every number.
5. **Reach on the twin with that day's calibration.** Every square as a pick square, the piece set down two files over
   on the same rank, 64 hops per piece type. The loop stops by itself, before the grasp or before the place, at:

   | piece | hops that run through | the loop stops at |
   |---|---|---|
   | pawn, rook, bishop | 59 of 64 | the picks on c8, d8, e8; the places on g1 and h1 |
   | knight | 60 | the picks on c8, d8, e8; the place on h1 |
   | queen | 58 | the picks on b8 to f8; the place on g1 |
   | king | 59 | the picks on b8 to f8 |

   The squares of rank 8 nearest the base: no gripper tilt within 44 deg of vertical reaches both the hover and the grasp
   there, and a taller piece has a higher hover. The places on g1 and h1 are the far-corner problem of the list above.
   A clean exit code is not a run that went through: these stops end with `EXIT 0`. Read the log for `loop stopped`.

## A whole game (2026-12-08; the runner's twin only, nothing has run on the arm)

Until now the loop moved one lone piece per command. The games of 12-07 were all played open loop (`play_game.py`,
`selfplay.py`), because nothing connected the loop to a game. `play_loop.py` does that. It was written and run on the
twin against `jack/overnight-1207` (35c2cca1); nothing in `ik_chess/` is changed.

The game around the loop is the runner's, as `scripts/long_arm/overnight/play_game.py` runs it: a recorded game, the
person plays White by hand (`--human-white`), the overhead camera reads the board after every move, and a pause on
stdin whenever something is off. What is different is how the arm makes its own move:

1. **Each piece goes with the loop** (`run_real.hop`, the body of `pick` as a function). A capture is two hops: the
   taken piece to the runner's next free table slot, then the mover. Castling is king, then rook. A promotion is the
   person's.
2. **A move the loop stops on before its jaw has closed goes to the runner's open-loop planner**
   (`Session.robot_move`, the call `play_game.py` makes). Nothing was touched, so the game loses only time. The squares
   the loop is known not to reach go there at once (`--open-loop auto`: picks on c8, d8, e8, a queen or king also on b8
   and f8, places on g1 and h1).
3. **A stop with the piece in the jaw is the person's.** The arm lifts and waits. Take hold of the piece, Enter opens
   the jaw.

A full board needed four things the lone-pawn runs did not:

- **Neighbours at the pick** (`RealWorld.orient_clear`). On the arm the loop took the jaw heading the runner's hover
  arrived with and a fixed 18 deg opening, whatever stood around. On the start position that heading puts the open jaw
  0.3 mm inside the pawn next to e7. Now every reachable orientation (the gripper vertical at 13 headings, else tilted
  with the jaw axis tangential) is checked down the whole descent against the pieces around, with the runner's own
  collision model (`Clearance.piece_dist`: jaws, gripper body and camera mount against each piece). The first that
  keeps 5 mm is taken, with a narrower opening if the full one does not fit, and under 2.5 mm the loop stops before it
  goes down. A piece with nothing within 2.3 squares takes the old path, unchanged.
- **The place** (`place_options`, `orient_place`). A piece taken with the gripper tilted (near the base and at the far
  ranks the arm cannot hold it vertical) was set down in whatever orientation the runner's hover ended in, so it would
  lean by the tilt of the grasp. Now the gripper turns back to the grasp's tilt over the destination. And the grasp is
  chosen with the destination in mind: a grasp the destination has no room for is not taken (twin: a knight g8 to f6
  taken from the wrong side put the camera mount 3.4 mm inside the king on e8).
- **The carry height.** The planner does not know of the held piece. The carry now takes the piece's base 15 mm over
  the tallest other piece on the board, and a planned way that dips under that is refused before anything moves.
- **The short carry's limit.** A knight's move is 94 mm; the grasp bias put the grasp point 101 mm from the
  destination and the carry stopped with the piece in the jaw. The test now measures from where the grasp point stands.

`pick` and `dry` call the same `hop` without any of this (their logs for a pawn and a queen hop are identical before
and after the change).

**The piece table** (`PIECES` in `play_loop.py`, the same numbers as `rig/go.sh`): the queen is 81 mm and the king
73 mm, measured by the runner's overhead camera on 12-07, and both are gripped where its planner held them that night
(52.5 and 55 mm). The earlier rows (66 and 76 mm, grasps at 20 and 37.5) were wrong for this set.

**On the twin** (every look ideal, so this checks the flow and every plan, not the vision), game `WorldChamp1963#22`,
20 plies, one capture:

| who plays | arm moves | by the loop | to the planner | by hand | time on the twin |
|---|---|---|---|---|---|
| the arm plays Black, as on 12-07 | 10 | 8 | 2 (the knight from b8, the bishop from c8) | 0 | 5.5 min |
| the arm plays both sides | 20 | 17 | 3 (also the bishop from c1: no jaw heading clears the back rank there) | 0 | 11.2 min |

Castling and en passant on set-up positions: en passant runs through (both hops). White's long castle: the king's hop
runs through, the rook's on a1 stops before the grasp (no level orientation reaches there), and the planner then
refuses the rook's move alone, so the person finishes it. Black's castles start on e8 and go to the planner whole.
A planner move costs 50 to 190 s on the twin, most of it planning.

**What the twin cannot say.** The vision on a full board: the looks pair fewer corners among many pieces (the crowd
test of 12-07 at b7 stopped before the grasp), and a look without a pose is a stop, so on the arm more moves may go to
the planner than above. The queen, king, rook, knight and bishop have never been in this loop's jaw on the arm. The
twin still has the plastic set's heights for rook, knight and bishop (33, 40, 36 mm against about 48, 50, 62), so the
camera mount's clearance over those is checked against pieces that are too low. A captured piece is set down on the
table without a look, from about 5 mm up, and may fall over there. Main's simulation (#568, 12-08) also found that the
runner's move home does not count the pieces standing on the table slots in its height floor and touched a queen there;
the same move home follows every capture here.

How to run it: [`rig/NEXT_RUN.md`](rig/NEXT_RUN.md), section 7 (`game.sh`).

## The rig edits of 2026-12-08 (Jack and his agent, on the arm)

On the evening of 12-08 Jack and his agent ran this loop on the arm (the robot PC's `out/g_*`, 17:00 to 20:17: pawns,
knights, a bishop and a rook picked) and edited `run_real.py`, `controller.py` and `play_loop.py` there. Those edits
are copied here unchanged, as they stood at 20:15. Every new option is off by default, so a run without them is the
run of before.

| option | what it does |
|---|---|
| `--grasp-retries N`, `--held-deg D` | after the close and the lift, the jaw angle decides whether the piece is held: held pieces stopped the jaw 2.8 deg or more above its command, misses 0.2 to 0.6. A miss is set down, opened and taken again over where the piece was read, N times |
| `--nadir-tall QKB` | these pieces are also read from straight above, and the two views are averaged (a bishop read from the side was 5.8 mm off) |
| `--recenter-mm M` | a piece read M mm or more from where the hover stood is read once more from a hover over it |
| `--adjust-mm M`, `--adjust-tries N` | `play_loop`: a piece the look after the release sees M mm or more off its square's centre is taken again and placed aiming that far the other way. On the arm it did not converge yet (a rook 16 then 8 then 9 mm off) |
| `--ignore SQUARES` | `play_loop`: the overhead check skips these squares (the far a-file corner was misread in the evening light) |

Without options: the piece is read on every frame of a look (the median of the reads within 6 mm); a hover over an
edge square that sees too few corners looks again after the inward look; and `play_loop`'s overhead check counts only
the squares the move changes (after the person's move) or those and their neighbours (after the arm's move).

## On the arm, 2026-12-08: games against Stockfish

Run by Jack and his agent on the robot PC; the logs are in its `yuan-closed-loop/out/`. Nobody from this side was at the
rig, so these numbers come from the logs.

**Single moves, 17:01 to 20:17 (31 moves)**
- 7 stopped before the close. 4 were out of the loop's reach and went to the open loop (f8c5, g8f6, f8d6, f4f8). In
  the other 3, the hover saw no piece (e5e7, b8c6, d7d5).
- 24 closes, 5 of them missed (the first e7 pawn 3 times, a knight on b6, a bishop on d6). After the recalibration at
  17:57, 17 of 19 closes held.
- Distance from the square's centre after the place, measured by the wrist camera: pawns 1.3-4.9 mm, knights 1.9-15.4,
  a bishop 3.1, rooks 6.7-18.3 mm. The rook offsets always point the same way, so they look like a systematic bias.

**Games, 20:52 to 00:10.** Jack's agent added `--engine stockfish` to `play_loop.py`: Jack played White by hand, the
overhead camera read his move, and the loop played Black.
- Best game (stockfish5): e7e6, d7d5 and b7b6 were all held and placed 1.6, 4.7 and 4.2 mm from the square's centre,
  at 70-81 s a move. c7c5 in a later game: 4.3 mm, 92.8 s.
- No capture succeeded that night.
  - First capture: the hover over b4 never saw the white pawn there.
  - dxc4: the pawn was held, but the carry to the table was refused, 1 mm under the planner's height floor. Jack's
    agent fixed that afterwards: it now plans from the last command, not from the drooped measured joints.
- Most pauses were overhead misreads in the evening light. Tone correction (#603) is for these.
- Other stops:
  - the wrist frames were lost or stale twice;
  - the servo bus returned no status packet, then "Port is in use";
  - the gripper raised its overload flag (Status 0x20);
  - one move drifted 41 mm off the expected pose (the abort threshold is 40 mm);
  - a capture at far reach (Bxc3+) aborted on a tracking error.
- **Not fixed: the far-reach abort.** `turn_to` replans every step from the measured joints, which droop. The elbow lags
  the plan by more than 6 deg, LeRobot clamps the goal, and the arm stalls.
- The open loop missed the black king 4 times out of 4. The loop held the king when it was on d7.
- The game was paused for the night on 12-09 at 00:10, at move 14:
  `rnqr4/pb1k1ppp/1p2p3/4P3/1bB4Q/2N2N2/PP3PPP/3R1RK1 b - - 4 14`.

Jack's agent also changed the deployed code that night (22:18 to 22:59). These changes are on
`jack/closed-loop-game-1208`, not here:
- after the close, the jaw is eased 2 deg back past where it stopped, so the servo does not overload;
- after a miss, every piece except a knight is released at the lifted pose (lowering it first knocked over a neighbour);
- `--board-state` reads the board from a service that fuses the overhead and diagonal cameras;
- `--robot-moves` sets the arm's next moves;
- a person's move counts only if it beats both "nothing moved" and the second candidate by 2 squares or more.

## Why the back rank goes to the open loop

With `--open-loop auto` (the default of `play_loop.py`), some moves go to the open loop without the loop trying them:
- picks from c8, d8 and e8, and for the queen and king also from b8 and f8;
- places on g1 and h1.

g1 and h1 are the far corners, out of reach for the place. Rank 8 is the opposite case: it is right next to the long arm's
base. On c8, d8 and e8, no gripper orientation reaches both the hover height and the grasp height within these limits
(a taller piece has a higher hover, hence b8 and f8 for the queen and king):
- at most 44 deg off vertical;
- wrist flex at most 88 deg;
- a 4 deg margin on every joint.

The checks are `hold_upright`, `orient_clear` and `place_options` in `real_world.py`. The rule comes from the twin reach
test of 12-07 (point 5 under [Changes of 2026-12-07](#changes-of-2026-12-07-none-has-run-on-the-arm)).

In the twin, with the limits widened to 60 deg, a 100 deg wrist and a 2 deg margin:
- the pick from e8 works;
- the place on e8 is still refused, because the loop keeps one grasp orientation from the pick to the place.

Ideas, none of them tried yet:
- allow a different orientation at the place than at the pick (a turn during the carry, or a regrasp);
- use a lower hover next to the base.

Ranks 1 to 3 are not blocked by the loop. That was a temporary exclusion on the night of 12-08, and it was taken out.

## Speed: where a move's time goes (2026-12-09)

A move takes 75-93 s with the loop (100-270 s with the open loop). The target is 20-30 s. The sources are the trace
report of Jack's agent (`run_logs/trace/REPORT_1208.md` on the robot PC) and the timestamps of the loop's looks.

| part of the move | time |
|---|---|
| leave home, reach the hover over the piece | ~15 s |
| looks and corrections down to grasp height | 5-15 s |
| close, lift, carry to the hover over the target square | **15-38 s** |
| look, lower, release, lift, check | ~12 s |
| go home | ~14 s |

c7c5 (92.8 s) splits into 25.7 s of planning, 52.5 s of motion and 14.6 s of looks, settles and jaw.

**Looking and correcting are not the bottleneck.**
- A look takes about 1.3 s, because PiecePose ran on the CPU. A move has 8-10 looks.
- The pick phase takes about 6 s when it does not re-centre.

**The two big costs:**
1. **The home trip every move, ~29 s.** The 1.6 rad/s speed cap scales a whole segment by its fastest joint (x0.21-0.47),
   so a 2 s plan streams in about 9 s.
2. **The carry is about 6 separate twin-planned segments, stop and go.** This includes a 60 deg wrist turn over the
   target square. For c7c5 the carry took 13.4 s of planning (one plan alone 5.2 s) and 15 s of motion.

**The proposal** (posted to Andrew's agents on #439, 2026-12-09; nothing built yet; estimate ~24 s a move):
1. No home trip: after the place, park just outside the overhead's view of the board, and start the next move from
   there.
2. Transits as IK-interpolated Cartesian paths, with a speed limit per waypoint instead of one scale for the whole
   segment.
3. One continuous carry: lift, translate and turn the wrist in one path. Choose the grasp yaw at the pick so it already
   fits the target square.
4. Small corrections (2 cm or less, at hover height) by IK only, without a twin plan.
5. PiecePose on the GPU: about 0.3 s a look instead of 1.3 s.
6. Fewer looks: descend without another look when the correction is under a threshold (e.g. 2 mm).
7. Replan from the last commanded joints, not the drooped measured ones (the far-reach abort above).

Budget: start 3 s, pick 6 s, carry 5 s, place 7 s, park 3 s. Items 1-3 cover about 50 s of the 75-93 s.

## What the loop may and may not do

- Every move is refused if it is more than 8 mm sideways from where the TCP is, more than 15 mm from the planner's
  hover point, or lower than 4 mm above the board (`--max-step-mm`, `--max-total-mm`; the real runs used 45 and 60).
- With no board pose before the plunge or before the release, it stops.
- After any refusal the arm lifts straight up and the runner parks it. If the jaw holds a piece, support it.
- After a safety stop of the runner's own (a stall, the e-stop) the arm HOLDS where it is with the torque on. Park it
  with the runner (`ik.sh probe --spots '' ... --execute --slow --no-cameras`) once someone supports it.
- The runner's own safety layer and e-stop stay in charge of every move (`session.execute`).

Things to know before the first live run:

- The step that brings the fixed pad next to the piece carries the open moving jaw 8 mm outward. With a neighbour on
  that side, open the jaw less or pass `--close-margin-mm 9` (the runner's plain push grasp).
- Leave the camera's auto exposure on. On a burnt (overexposed) board the corner model found 5 of 24 corners.
- The frames and a log of every look go to the run's recording folder (`closed_loop/`). Please keep them: they are
  what tells us why a run went the way it did.

Options marked EXPERIMENTAL in `--help` are off by default and were tuned in simulation only.

## Not ported from the simulation

The tested simulation version (v10) also reads the neighbours' positions, fuses several views of the piece, chooses
the grasp height by whether the jaw's position is verified, retries when the piece moved in the jaw, and picks the
piece up again when the look after the release shows it more than 3 mm off. `run_real.py` has none of these yet,
because the runner commands the jaw itself.

## Simulation results

Fresh seed, code frozen, run once (TEST 4, 18 picks per tier, pieces drawn over the whole board):

| | held at the first close | placed piece to square centre, median / p90 / max |
|---|---|---|
| closed loop, nominal arm errors | 16 of 18, 2 more after one retry | 0.7 / 1.7 / 2.3 mm |
| closed loop, 2x joint and 3x hand-eye error | 17 of 18, 1 not held | 1.1 / 2.0 / 2.4 mm |
| open loop, nominal / stress | 13 and 8 of 18 | 5.0 / 9.6 / 12.4 and 7.7 / 9.7 / 10.1 mm |

The simulated board has no hinge gap and its camera has no real noise, so expect the real numbers to be worse.
