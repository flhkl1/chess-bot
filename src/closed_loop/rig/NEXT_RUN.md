# Next rig session: what to run, in order

Written 2026-12-06 for whoever is at the rig, or their agent. It takes about 40 minutes of rig time. Background and the
list of open problems: [`../README.md`](../README.md), section "Real arm, 2026-12-06".

Three things changed since the runs of that night. **None of them has run on the arm.**

| change | what it should cure |
|---|---|
| the grasp point is corrected in the gripper frame (`GBIAS`, default `-3.9,-6.5,-8.5`) | the jaw closing on nothing at b7, the pawn held near the edge of the pads |
| a plan after the release starts next to the last command | the gripper jumping 4 to 7 mm after a release (the pawn placed 17 mm off at e3) |
| the piece model is retrained for this set and runs at input size 800 (`PPSZ`, `PPW`) | the pawn not found in the close looks, and read as a bishop or a king |

## Before the first run

- **Someone stands at the robot** for every real run, hand near the power switch. `go.sh` without `dry` moves the arm.
- Stop a run from any shell: `touch ~/Desktop/chess/chess-bot-long-arm/ESTOP`. The arm HOLDS its pose with the torque
  on. Remove the file before the next run.
- One run at a time. The launcher takes the arm lock and refuses to start while another real run holds it.
- The empty 42 mm board, rank 8 on the arm's side, one dark pawn. Camera auto exposure on.
- Is the shoulder spring on?
  - Spring OFF (as on 12-06 after 00:30): the defaults `SAG=38 SEED=1`. Stay on ranks 4 to 8: the shoulder stalled
    over h2.
  - Spring ON: put `SAG=12 SEED=0.35` in front of every `go.sh` below.

## 1. Deploy (no arm, 2 minutes)

On the robot PC. This replaces the loop's code in `~/Desktop/chess/yuan-closed-loop` (Yuan's own folder) and keeps the
old copy next to it. Nothing in `chess-bot-long-arm` is touched.

```
git clone --depth 1 -b closed-loop-wrist https://github.com/flhkl1/chess-bot.git ~/Desktop/chess/yuan-closed-loop/repo   # or: git -C .../repo pull
~/Desktop/chess/yuan-closed-loop/repo/src/closed_loop/rig/deploy.sh
cd ~/Desktop/chess/yuan-closed-loop
gh release download piecepose-v2-set42 -R flhkl1/chess-bot -D weights && (cd weights && sha256sum -c SHA256SUMS.txt)
export PPW=~/Desktop/chess/yuan-closed-loop/weights/pose_v2_set42.pt
```

Without `gh`: `curl -L -O --output-dir weights https://github.com/flhkl1/chess-bot/releases/download/piecepose-v2-set42/pose_v2_set42.pt`
(sha256 `f6adbbf3b209b227d587d4d28392a120200216252f1df9826bf30aea22371878`).

Without `PPW` the loop uses the old piece model. That is enough for sections 2 to 4 (one pawn: a piece of any class
on the square is accepted). Section 5 needs the new one.

`go.sh` reads `ik_real_long.wristonly.json` in that folder. It is there since 12-06: a copy of
`chess-bot-long-arm/calib/ik_real_long.json` without the overhead camera.

## 2. Dry run (twin only, no arm, 20 seconds)

```
./go.sh b7 e5 n_dry dry && tail -5 out/n_dry.log
```

Expect a `post-release look:` line and `EXIT 0`. Anything else is a fault of the deploy, not of the rig.

## 3. The grasp point: b7 and e5, four hops

b7 is where the jaw closed on nothing on 12-06. Put the pawn on b7, in the middle of the square.

```
./go.sh b7 e5 n1 && ./go.sh e5 b7 n2 && ./go.sh b7 e5 n3 && ./go.sh e5 b7 n4
```

After each hop read `out/NAME.log` (the per-look summary is at its end) and write down, for the table below:

- `jaw closed: commanded -7.0 deg, reads X deg`. X within half a degree of the command means nothing is in the jaw
  (12-06: -6.7). A held pawn stops the jaw clearly earlier.
- `post-release look:` `seen_err_mm` is where the loop sees the pawn against the square's centre after the release.
- From the person at the robot, in words:
  - at the close, is the pawn in the middle of the pads' length, or toward their tips, or toward the palm? By about
    how many mm?
  - did a tip touch the board, or did the pads close above the pawn's collar?
  - where did the pawn end against the square's centre (a ruler is fine)? `seen_err_mm` has never been checked
    against a ruler.

If the jaw closes on nothing, or the pawn sits at the pads' edge: repeat the same hop with `GBIAS=-3.9,-1.4,-8.5`
(that night's value) and with `GBIAS=-3.9,-10,-8.5`, and note which of the three centres the pawn. The second number
is the one in doubt (somewhere from -5 to -10).

## 4. A tour: ten hops over ranks 4 to 7

Only when section 3 holds the pawn. Start with the pawn on b7. One hop per command, so that every result is looked at
before the next one. After a failed hop put the pawn on the next square by hand and go on.

```
./go.sh b7 d6 t01    ./go.sh d6 g7 t02    ./go.sh g7 e4 t03    ./go.sh e4 c5 t04    ./go.sh c5 h6 t05
./go.sh h6 a5 t06    ./go.sh a5 f4 t07    ./go.sh f4 c7 t08    ./go.sh c7 g5 t09    ./go.sh g5 d4 t10
```

With the spring ON and the tour clean, the far ranks: `d4 e3`, `e3 c2`, `c2 f2`, `f2 e4`. Run each one with `dry`
first. a1 and h1 are out of reach for this code (see the README): skip them.

## 5. Neighbours (optional, needs `PPW`)

Never run on the arm. Pawns on d5, e5 and f5; the one on e5 goes to e4.

```
FEN="8/8/8/3ppp2/8/8/8/8 w - - 0 1" ./go.sh e5 e4 nb1
```

Other piece types are not prepared: `go.sh` carries the pawn's grasp height, radius and jaw angles.

## What a stop means

| the log says | what it is | do |
|---|---|---|
| `NO POSE` at the first look, then `loop stopped` | the board's lattice was not found; with the spring off the hover is about 30 mm lower than the joints say | check `SAG` / `SEED` against the spring, run it once more |
| `loop stopped: ... step` or `total` | a limit of the loop's own (`STEP`, default 45 mm; `TOTAL`, default 60 mm), not a fault of the arm | read the look before it: is the pawn where the log says? |
| a stall or `SafetyAbort` from the runner | out of reach, or the arm is blocked | do not repeat it. The arm holds: support it and park it as the README says |
| the jaw closes on nothing | the grasp point | section 3's three `GBIAS` values |

## What to send back

- A table, one row per hop: name, held or not, the jaw's reading, `seen_err_mm`, the ruler's value, a few words.
- Keep `out/NAME.log` and the folders `out/NAME/` on the robot PC. People walk through the wrist frames, so the
  frames do not go into git; logs and `looks.jsonl` may.
- Fixes: commit to `closed-loop-wrist` (or a branch off it) with the prefix `cb-9 (#9):`, one cause per commit, and
  say in the message whether the change ran on the arm.
