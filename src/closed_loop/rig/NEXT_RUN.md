# Next rig session: what to run, in order

Written 2026-12-07 for whoever is at the rig, or their agent. It replaces the sheet of 12-06, whose sections 1 to 4 were
run that night (results: [`../README.md`](../README.md), section "Real arm, the night of 2026-12-06"). About 40 minutes
of rig time.

Five things changed since those runs. **None of them has run on the arm.**

| change | what it should cure |
|---|---|
| `SAG` and `SEED` default to 0; the first look starts from FK and tries the droop model only when FK finds no pose | the rig's calibration of 12-07 holds the sag itself: the old values would add it a second time |
| `go.sh` reads the runner's config as it is at that moment | its own copy was a day behind the runner's on 12-07 (no `setup.surface`, another shoulder limit) |
| the look after the release goes low first and ends at the carry height | the runner's move home started with parts of the gripper at 48 to 52 mm, under its floor |
| a look that pairs only 3 to 5 board corners still gives a pose (`PRIOR`, default 1) | the place on b7: three looks without a pose in n4, two in n2, the pawn released blind |
| `PIECE=r`, `n`, `b`, `q`, `k` | the other piece types (grasp height, radius and jaw angle per type) |

## Before the first run

- **Someone stands at the robot** for every real run, hand near the power switch. `go.sh` without `dry` moves the arm.
- Stop a run from any shell: `touch ~/Desktop/chess/chess-bot-long-arm/ESTOP`. The arm HOLDS its pose with the torque
  on. Remove the file before the next run.
- One run at a time. The launcher takes the arm lock and refuses to start while another real run holds it.
- The 42 mm board, rank 8 on the arm's side, empty except for the piece of the run. Camera auto exposure on.
- **The room's light on.** The rig has no light of its own and the loop sees only through the wrist camera: in a dark
  room every look ends in `NO POSE`. If the live page's night view (#535) was used before, check that it is off: it
  sets the wrist camera to a 1 s exposure.
- The calibration is the one applied on 12-07 at 14:47 (flat top), spring on. If the rig was put back to an older one:
  `SAG=12 SEED=0.35` in front of every `go.sh` (spring on), `SAG=38 SEED=1` (spring off).

## 1. Deploy (no arm, 2 minutes)

On the robot PC. This replaces the loop's code in `~/Desktop/chess/yuan-closed-loop` (Yuan's own folder) and keeps the
old copy next to it. Nothing in `chess-bot-long-arm` is touched.

```
git -C ~/Desktop/chess/yuan-closed-loop/repo pull
~/Desktop/chess/yuan-closed-loop/repo/src/closed_loop/rig/deploy.sh
cd ~/Desktop/chess/yuan-closed-loop
export PPW=~/Desktop/chess/yuan-closed-loop/weights/pose_v2_set42.pt
```

## 2. Dry runs (twin only, no arm, 20 seconds each)

```
./go.sh b7 e5 n_dry dry && tail -3 out/n_dry.log
PIECE=k ./go.sh d6 f5 k_dry dry && tail -3 out/k_dry.log
```

Expect a `post-release look:` line and `EXIT 0` in both. Anything else is a fault of the deploy, not of the rig.

## 3. The pawn on the new calibration: four hops

Put the pawn on b7, in the middle of the square.

```
./go.sh b7 e5 n1 && ./go.sh e5 b7 n2 && ./go.sh b7 e5 n3 && ./go.sh e5 b7 n4
```

After each hop read `out/NAME.log` (the per-look summary is at its end) and write down:

- The first look, `hover0`. A pose at once means FK alone was enough. `NO POSE` there, then `loop stopped`: run the
  hop once more with `SAG=12 SEED=0.35` and say which of the two found the board.
- At the hover, are the open jaw's tips clearly above the pawn's top? (With the sag counted twice they would stand
  higher than on 12-06; with it not counted at all, lower.)
- `jaw closed: commanded -7.0 deg, reads X deg`. A held pawn read -2.8 to -4.2 on 12-06. X within half a degree of
  the command means nothing is in the jaw.
- The looks of the place on b7 (`ppre0`, `pfinal0` in n2 and n4). On 12-06 they had no pose. Now they should show the
  mode `prior` with 4 or 5 corners, and the pawn should come down on the square, not beside it.
- `post-release look:` `seen_err_mm`, and the same by ruler.
- After the release the arm should rise to about 90 mm before the runner moves it home, and the pawn should still
  stand after that move (it was knocked over once on 12-06, at t09).

## 4. One hop per piece type

Never run on the arm with this loop. One piece on the board at a time, in the middle of its square. A capital letter
is a white piece (`PIECE=R`).

```
PIECE=r ./go.sh d6 f5 r1      PIECE=b ./go.sh d6 f5 b1      PIECE=n ./go.sh d6 f5 kn1
PIECE=k ./go.sh d6 f5 k1      PIECE=q ./go.sh d6 f5 q1
```

| piece | height | grasp height (TCP) | jaw command | where the numbers come from |
|---|---|---|---|---|
| pawn | 42 (it measures 36 to 37) | 16 | -7 | this loop, 12-06: 14 of 14 held |
| rook | 48 | 20 | -6 | the open-loop test of 12-07 held it there (jaw -1.8) and set it down standing |
| bishop | 62 | 22.5 | -6 | the same (jaw -1.8) |
| knight | 53 | 17.5 | -2 | the same (jaw +2.4) |
| king | 73 | 55 | -3 | measured by the runner's overhead camera on 12-07; its planner held the king there that night |
| queen | 81 | 52.5 | -3 | the same. Gripped lower (27.5) it turned in the jaws |

All in mm and degrees. The jaw command is about 4 degrees below where the jaw should stop on the piece, as for the pawn.

For each piece write down:

- `jaw closed: commanded C deg, reads X deg`. If X is less than 2.5 or more than 6 degrees above C, repeat the hop
  with `CLOSE=` X minus 4.
- From the person at the robot: where do the pads sit on the piece? Does it lean or turn in the jaws at the lift or on
  the way? Does it stand after the release, and how far from the square's centre?
- Queen and king are gripped high (52.5 and 55 mm), where the runner's planner held them on 12-07. The jaw command
  (-3) is computed from their measured outlines, not read on the arm: use the rule above after the first close.

Squares the twin refuses for a tall piece are listed in the README. The loop stops by itself there, before the grasp.

## 5. The far ranks (pawn)

Not run on 12-06. Run each one with `dry` first.

```
./go.sh e5 d4 f1    ./go.sh d4 e3 f2    ./go.sh e3 c2 f3    ./go.sh c2 f2 f4    ./go.sh f2 e4 f5
```

## 6. A crowded board (optional)

Never run on the arm. Pawns on d5, e5 and f5; the one on e5 goes to e4.

```
FEN="8/8/8/3ppp2/8/8/8/8 w - - 0 1" ./go.sh e5 e4 nb1
```

With many pieces on the board the first look may pair too few corners (the crowd test of 12-07 at b7 stopped before
the grasp). `PRIOR=2` lets the first look use the same few-corner fit from FK. It leans on the calibration: on the 135
labelled looks of 12-07 it never took a wrong corner, but a rig whose FK is 30 mm off would. Try it only after section
3 found the board from FK at the first look.

## 7. A whole game (after sections 3 and 4 went through)

Never run on the arm. `game.sh` plays a recorded game with the loop: the same game, the same pauses and the same
overhead check after every move as `scripts/long_arm/overnight/play_game.py`, but each piece is found by the wrist
camera before the grasp and set down by the board's lattice. How it works and what the twin showed:
[`../README.md`](../README.md), section "A whole game".

It needs the overhead camera, so it uses the runner's config as it is. Nothing else may hold the cameras.

```
./game.sh g_dry dry                       # twin only, 6 minutes: which moves the loop makes, which go to the planner
MOVES="e7e5,g8f6,f8c5" ./game.sh g_3      # REAL ARM: three moves from the start position, the arm makes each
./game.sh g_22                            # REAL ARM: WorldChamp1963#22, you play White by hand, the arm Black
```

It runs in the foreground and asks on stdin. Enter = done or made by hand, `r` = once more with the arm, `q` = stop.

What happens on a stop:

| the log says | then |
|---|---|
| `STOPPED at hover` or `at pick`, then `the runner's open-loop planner makes ...` | nothing was touched: the planner makes this one move as on 12-07, the game goes on |
| `... not for the loop (--open-loop auto)` | a square the loop cannot reach (picks on c8, d8, e8; a queen or king also on b8 and f8; places on g1, h1): the planner makes the move |
| `PAUSE: the arm holds the ... over the board` | the loop stopped with the piece in the jaw. Take hold of the piece, Enter opens the jaw; then make the move by hand, or put the pieces back and answer `r` |
| `PAUSE: the loop made the first part of ...; the rest, ..., the planner refuses` | half of a castle is made and neither the loop nor the planner reaches the other piece (twin: the rook on a1). Make the named hop by hand, Enter |
| `PAUSE: after ply N ... the board does not read as expected` | the overhead camera disagrees: put the board right, Enter |
| `HOT [...]` | a servo at 50 C or more: the arm waits parked until all are at 42 C or under, then goes on by itself |

For each move write down what `out/NAME.log` says (`PLY N san: loop | runner | hand`), and by eye: did the open jaw
touch a neighbour on the way down or at the release, and does the piece stand in its square? The last line (`GAME:`)
counts the moves by who made them; `out/NAME/play_loop.json` has one row per move.

Known limits, all from the twin: the twin still has the plastic set's heights for rook, knight and bishop, so the
clearance of the camera mount over those is checked against pieces 10 to 25 mm too low. A captured piece is set down
on the table without a look: from about 5 mm up, it may fall over there.

## What a stop means

| the log says | what it is | do |
|---|---|---|
| `NO POSE` at the first look, then `loop stopped` | the board's lattice was not found from FK or the droop model | check the light, then section 3's `SAG=12 SEED=0.35` |
| `loop stopped: no orientation with level jaws ...` | the square is too near the base for this grasp height | another square; nothing is wrong with the arm |
| `loop stopped: ... step` or `total` | a limit of the loop's own (`STEP`, default 45 mm; `TOTAL`, default 60 mm), not a fault of the arm | read the look before it: is the piece where the log says? |
| a stall or `SafetyAbort` from the runner | out of reach, or the arm is blocked | do not repeat it. The arm holds: support it and park it as the README says |
| the jaw closes on nothing | the grasp point | `GBIAS=-3.9,-1.4,-8.5` and `GBIAS=-3.9,-10,-8.5`: which of the three centres the piece on the pads? |

## What to send back

- A table, one row per hop: name, piece, held or not, the jaw's reading, `seen_err_mm`, the ruler's value, a few words.
- Keep `out/NAME.log` and the folders `out/NAME/` on the robot PC. People walk through the wrist frames, so the
  frames do not go into git; logs and `looks.jsonl` may.
- Fixes: commit to `closed-loop-wrist` (or a branch off it) with the prefix `cb-9 (#9):`, one cause per commit, and
  say in the message whether the change ran on the arm.
