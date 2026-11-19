# Chess robot on an SO-101

An SO-101 arm that moves chess pieces from text commands ("Move the king to b3"), and plays chess against you.
It builds on Kripner's SO-101 chess robot ([blog](https://www.kripner.com/posts/chess-robot),
[code](https://github.com/Kripner/vla-chess), [real demos](https://huggingface.co/datasets/Kripi/so101-chess-king-moves-real)).

| What | Status |
|---|---|
| Simulator (Kripner's MuJoCo twin of his station) | works, on Linux and Mac |
| Our π0.5 king checkpoint `pi05_king_reach_v1` | trained on **simulated** demos only; no success rate yet ([#2](https://github.com/flhkl1/chess-bot/issues/2)) |
| Running it from text commands | works in the simulator; real-arm code ready, **not yet run on hardware** ([#4](https://github.com/flhkl1/chess-bot/issues/4)) |
| Fine-tuning on real demos | notebook ready (Part 2: Kripner's 261, Part 3: ours) ([#3](https://github.com/flhkl1/chess-bot/issues/3)) |
| Playing chess | Stockfish + rules work; a person does the robot's non-king moves for now ([#6](https://github.com/flhkl1/chess-bot/issues/6), [#7](https://github.com/flhkl1/chess-bot/issues/7)) |

**The plan in one line:** copy Kripner's physical setup, calibrate, fine-tune our checkpoint on real demos
(his first, then ours if needed), then grow from king moves to every piece and full games.

---

## 0. Set up (once)

Linux (tested on Ubuntu, RTX 4060 laptop). For the Mac, see `docs/SETUP.md`.

```bash
git clone https://github.com/flhkl1/chess-bot.git && cd chess-bot
bash setup/linux_env.sh      # venv (.venv), LeRobot 0.6.1, MuJoCo 3.12, Kripner's code in third_party/vla-chess
source setup/env.sh          # in EVERY new shell
pytest tests                 # 41 tests, ~1 min, no hardware needed
```

`setup/env.sh` also keeps the arm calibrations in `calib/lerobot/` (committed, because the team shares one robot)
and datasets in `data/lerobot/`.

## 1. Try it in the simulator

```bash
python src/sim/watch_expert.py --moves 6        # watch Kripner's scripted expert move the king (a window opens)

# our trained checkpoint, typing commands (needs the checkpoint: step 2; and a GPU with >= 16 GB,
# or add --offload to stream the weights from RAM, which is slow)
python src/robot/run_policy.py --robot sim --king-at e2
#   command> Move the king to b3
#   command> the king is on e4        (tell it where the king is)
#   command> where / quit

python src/robot/run_policy.py --robot sim --policy stub --king-at e2 --once "king to b3"
#   no checkpoint, no GPU: a stand-in policy that holds still, to test the loop (it "misses", that's expected)

python src/game/play_chess.py --executor human  # play chess; the robot's moves are printed as steps for you to do
```

Install Stockfish for the game: `sudo apt install stockfish` (or `--engine random` to test without it).

## 2. Get the checkpoint

Jack shared the Drive folder `chess_pi05` (training log, simulated dataset, checkpoint). You need rclone with a Google
Drive remote that can see it (`rclone config`, once).

```bash
bash scripts/get_checkpoint.sh --dry-run     # what it would copy: pretrained_model/, ~9.4 GB
bash scripts/get_checkpoint.sh               # -> checkpoints/pi05_king_reach_v1/pretrained_model
```

**How this checkpoint was trained.**
- **The data:** 400 demos generated in Kripner's simulator by his scripted "human-like" expert. These are the first
  400 of his paper's simulated training set. The board, light and camera positions never changed; only the king's
  spot in its square (±8 mm) and the hand motion varied. 300 successful demos trained it and 30 validated it.
- **The model:** π0.5 (`lerobot/pi05_base`) learned two things at once. One is which stage of the move it is in
  (approach, pick, transport, place, home). The other is the next 50 joint targets, 3.3 s ahead at 15 Hz. It saw
  both camera images, the 6 joint angles and the instruction "Move the king from e2 to e4". It trained for
  6,400 steps (1.31 passes), about 10 h on Colab.
- **What it did not see:** no real image, and none of Kripner's 261 real demos (`src/policy/train_pi05.ipynb`,
  Part 1).

## 3. Build the setup: copy Kripner's

The checkpoint never sees a board position. It only knows where the squares are because they were in the same
place in every training episode. So the real arm, board, king and cameras have to match his.

- **Arm.** An SO-101 follower, plus a leader arm for recording demos.
- **Cameras.** Two InnoMaker U20CAM-1080P ([B0CNCSFQC1](https://www.amazon.com/dp/B0CNCSFQC1)), the model in
  Kripner's calibration files.
  - **Overhead:** on TheRobotStudio's
    [overhead mount for 32x32 modules](https://github.com/TheRobotStudio/SO-ARM100/tree/main/Optional/Overhead_Cam_Mount_32x32_UVC_Module).
    Kripner used it ("printed overhead camera stand"). The arm sits on its printed arm base, and that fixes where
    the camera is relative to the arm. You do not measure the camera position; you check it in step 4c.
  - **Wrist:** most likely the
    [official 32x32 wrist mount](https://github.com/TheRobotStudio/SO-ARM100/tree/main/Optional/Wrist_Cam_Mount_32x32_UVC_Module)
    (it recommends the same camera). The overlay in 4c tells you if it matches.
- **Board.** It must have **30.9 mm squares** (a 247.5 mm playing area). Its top surface is **23.5 mm above the
  table**: Kripner's board is a thick slab.
  - **Position:** centred on the arm and square to it, with the slab's near edge **15 mm in front of the camera
    stand's base plate**.
  - **Orientation:** rank 8 nearest the arm, the h-file on the arm's left (h8 near-left, a1 far-right).
  - **Is our Amazon set right?** Measure it ([#5](https://github.com/flhkl1/chess-bot/issues/5)). A board with
    2.25 in squares is too big: its far corner is ~0.54 m away and the SO-101 reaches ~0.30-0.33 m straight down.
    The fallback is to print the simulator's own board at true size and glue it on a 23.5 mm slab. That matches
    the geometry and the look the checkpoint trained on.
- **King.** 63 mm tall, 20.6 mm base, gripped where it is ~18 mm wide, 12.8 g. His scanned king is
  `third_party/vla-chess/assets/chess/king_lp.obj`. He made it from a photo with SAM 3D, then rescaled it to the
  measured size. You only need your own model if you regenerate simulated data with your pieces.

The pose every move starts and ends in, and the folded rest pose:

![READY and rest poses](docs/ready_pose.jpg)

## 4. Calibrate

### 4a. The arm (LeRobot)

```bash
source setup/env.sh                 # so the files land in calib/lerobot/ (shared, committed)
lerobot-find-port                   # unplug/replug to see which /dev/ttyACM* is which arm
lerobot-calibrate --robot.type=so101_follower --robot.port=/dev/ttyACM0 --robot.id=so101_long_follower   # the LONG arm: id so101_long_follower (see the warning below)
lerobot-calibrate --teleop.type=so101_leader --teleop.port=/dev/ttyACM1 --teleop.id=leader               # the leader stays STOCK
git add calib/lerobot && git commit -m "calib: arm calibration" && git push
```

> [!WARNING]
> **The follower is the LONG arm (+140/+150 mm) and its LeRobot id is `so101_long_follower`** (calibration file `calib/lerobot/robots/so_follower/so101_long_follower.json`;
> any id containing "long" is treated as long). Sweep its **shoulder_lift only down to the spring post**, never force it past, and never edit the calibration JSON by hand.
> **Never use `lerobot-teleoperate`, `lerobot-record` or `src/policy/record_demos.py`'s stock path with it**: LeRobot centres each joint on the middle of its calibrated range, the post cuts the
> long arm's shoulder range, and the stock chain drives that joint about 21 degrees off (in simulation: picks missed by 110 mm, pieces knocked over). Use
> `src/robot/arms/leader_stock/teleop_long.py` (teleoperation) and `record_long.py` (recording) in three stages: `--dry-run` (the follower is never connected), `--check-only` (read-only),
> then live with `--i-am-at-the-robot`. Steps and the reasons: [docs/LEADER_STOCK.md](docs/LEADER_STOCK.md), "Teleop and calibration steps". After `source setup/env.sh`, the shell
> functions `lerobot-teleoperate` and `lerobot-record` refuse the long follower and print the right command.

- **Hold the middle pose carefully.** When it asks for "the middle of the range", hold the pose from the LeRobot
  SO-101 docs. Our code converts your joint numbers to Kripner's exactly (`src/robot/joint_bridge.py`), but only if
  both arms held the same middle pose. The overlay in 4c shows if they didn't.
- **Already calibrated without `env.sh`?** Copy the files from
  `~/.cache/huggingface/lerobot/calibration/robots/so_follower/so101_long_follower.json` (and
  `teleoperators/so_leader/leader.json`) into `calib/lerobot/` at the same subpaths.

### 4b. The cameras (lens calibration, once per camera)

1. **Print.** Print `calib/charuco_7x5_30mm_letter.pdf` (`_a4` for A4) at 100% / "actual size". Check that the
   ruler reads 100 mm and a square 30 mm. Tape the sheet flat to cardboard; tape on the black corner squares is
   fine.
2. **Take photos:**
   ```bash
   ls /dev/video*      # each USB camera usually shows up as two nodes; the first of each pair is the image
   python src/robot/calib_charuco.py capture --source 0 --out calib/photos/overhead
   ```
   A live window shows how many corners it sees. Hold the board still and press Space; Q quits. Take 20-25 photos:
   near and far, tilted 30-45° every way, and with the board touching **every corner and edge of the frame**. That
   last part pins down the lens edges.
3. **Calibrate:**
   ```bash
   python src/robot/calib_charuco.py calibrate "calib/photos/overhead/*.jpg" --square_mm 30 \
       --camera overhead --out calib/camera_intrinsics_overhead.json      # aim for RMS < 0.5 px
   ```
4. **The wrist camera:** do the same with `--source 2`, `calib/photos/wrist` and `--camera wrist`, writing
   `calib/camera_intrinsics_wrist.json`.
5. **Commit** both JSON files.

### 4c. Line the setup up with the simulator

```bash
python src/robot/check_setup.py overhead --port /dev/ttyACM0 --overhead 0 --wrist 2 --king e2
python src/robot/check_setup.py wrist    --port /dev/ttyACM0 --overhead 0 --wrist 2 --king e2
```

- **What it does:** the arm moves slowly to READY, then shows the live camera with the simulator's edges in green.
  Move the camera mount, the board and the king until the green edges sit on the real ones.
- **Align the overhead camera to things that don't move:** the arm's base, the table and the board. The arm's
  links also show any arm-calibration error.
- **Reading the wrist view:** if the board matches but the gripper doesn't, the wrist camera or the arm
  calibration is off.
- **Arm still off?** If the cameras and the board line up but the arm lands off the squares, your joints read
  differently from Kripner's. Put per-joint offsets (degrees, his units) in `calib/joint_residual_deg.json`, e.g.
  `{"shoulder_pan": 1.5, "wrist_flex": -2.0}`. They are added to every reading and subtracted from every command.
  A tool to measure them is [#8](https://github.com/flhkl1/chess-bot/issues/8).
- **Keys:** 1 live, 2 sim, 3 blend, e edges, s save, q quit.
- **Try it without hardware:** `--sim --board-offset 10,0,2` shows what a board 10 mm off and turned 2° looks like
  (below).

![check_setup with a misplaced board](docs/check_setup_example.jpg)

## 5. Run it on the real arm

```bash
python src/robot/run_policy.py --robot real --port /dev/ttyACM0 --overhead 0 --wrist 2 --king-at e2 --dry-run
python src/robot/run_policy.py --robot real --port /dev/ttyACM0 --overhead 0 --wrist 2 --king-at e2
#   command> Move the king to b3
```

> [!WARNING]
> This step runs the POLICY. Do not teleoperate the long arm to "try it": for any teleoperation use the long-arm wrapper, not `lerobot-teleoperate`:
> ```bash
> python src/robot/arms/leader_stock/teleop_long.py --leader-port /dev/ttyACM1 --leader-id leader --follower-port /dev/ttyACM0 --dry-run                          # 1. the follower is never connected
> python src/robot/arms/leader_stock/teleop_long.py --leader-port /dev/ttyACM1 --leader-id leader --follower-port /dev/ttyACM0 --check-only --i-am-at-the-robot      # 2. read-only start check at READY
> python src/robot/arms/leader_stock/teleop_long.py --leader-port /dev/ttyACM1 --leader-id leader --follower-port /dev/ttyACM0 --i-am-at-the-robot                   # 3. live, you at the robot
> ```
> (follower id defaults to `so101_long_follower`; see [docs/LEADER_STOCK.md](docs/LEADER_STOCK.md).)

- **Dry run first.** `--dry-run` sends no motor commands. It checks the cameras, the joints and how long one plan
  takes; 0.3 s or less keeps up with the 15 Hz loop.
- **Safety:** keep a hand on the power switch for the first moves. Steps are capped at 8° per tick.
- **Ending:** Ctrl+C stops it and folds the arm to rest.
- **Expectations:** with the simulation-only checkpoint, expect misses. Kripner's simulation-trained π0.5 was
  "terrible in reality". That is what step 6 is for.

## 6. Fine-tune on real demos

> [!WARNING]
> **Recording your own demos with the long arm** goes through `record_long.py` (or `src/policy/record_demos.py`, which now routes the long arm through it), NEVER through `lerobot-record`:
> the recorded `action` must be the corrected command that was sent to the follower (offset + shoulder_lift clip), not the raw leader reading. Same three stages, one move per call:
> ```bash
> python src/policy/record_demos.py --dataset local/my_king_moves --n 20 --king-at e2 --follower-port /dev/ttyACM0 --leader-port /dev/ttyACM1 --overhead 0 --wrist 2 --dry-run          # 1. nothing is sent or recorded
> python src/policy/record_demos.py --dataset local/my_king_moves --n 20 --king-at e2 --follower-port /dev/ttyACM0 --leader-port /dev/ttyACM1 --overhead 0 --wrist 2 --check-only    # 2. read-only
> python src/policy/record_demos.py --dataset local/my_king_moves --n 20 --king-at e2 --follower-port /dev/ttyACM0 --leader-port /dev/ttyACM1 --overhead 0 --wrist 2 --i-am-at-the-robot  # 3. live
> ```
> Clip events are stored per episode in `<dataset>/meta/teleop_long.json`. Details: [docs/LEADER_STOCK.md](docs/LEADER_STOCK.md).

### 6a. Kripner's 261 real demos, first ([#3](https://github.com/flhkl1/chess-bot/issues/3))

They are real teleoperation on **his** arm, cameras and board. Fine-tuning on them teaches the policy what real
images look like for that setup, which is close to ours once step 3 is done. Open `src/policy/train_pi05.ipynb`
in Colab (A100) and run **Part 2**: it starts from `pi05_king_reach_v1`. Then download the result:

```bash
bash scripts/get_checkpoint.sh --run pi05_king_real_v1 --step <newest step>
export CHESS_CKPT=checkpoints/pi05_king_real_v1
```

### 6b. When to record your own demos

Try 10 moves with the Part 2 checkpoint after step 4c lines up. Record your own demos if fewer than ~7 land.

- **Start:** 50 demos. Add 50-100 more aimed at what fails.
- **Scale:** Kripner trained his chess skills on 567 + 281 + 166 real episodes.

### 6c. Record, prepare, train

```bash
python src/policy/record_demos.py --dataset local/my_king_moves --n 20 --king-at e2 \
    --follower-port /dev/ttyACM0 --leader-port /dev/ttyACM1 --overhead 0 --wrist 2
python src/policy/prepare_demos.py local/my_king_moves
bash src/policy/zip_dataset.sh my_king_moves      # then upload data/my_king_moves.zip to My Drive/chess_pi05/
```

- **Every episode** starts and ends at READY. Move the leader there, press Enter, do the move, bring the leader
  back to READY and hold still until it stops (20 s).
- **Each move starts where the last one ended**, a chain like Kripner's.
- **Grade each one:** good, mid (on the square but sloppy), bad, or drop.
- **What `prepare_demos.py` does:**
  - converts the joints from your calibration to Kripner's units, which the checkpoint uses;
  - recomputes the normalization stats;
  - marks the 5 stages automatically from the fingertip position and the gripper, after fitting where the board
    is from the demos themselves. On Kripner's 260 real demos it marks 250, within 0-7 frames (median) of his own
    marks (`RESULTS.md`).
- **Then train:** in Colab, upload your two `calib/camera_intrinsics_*.json` to `My Drive/chess_pi05/calib/` and
  run notebook **Part 3**.

## 7. Play chess

```bash
python src/game/play_chess.py --executor human                       # works today
python src/game/play_chess.py --executor robot --robot real --port /dev/ttyACM0 --overhead 0 --wrist 2
```

- **Moves:** you type yours (`e4`, `Nf3`, `O-O`, `e2e4`). Stockfish (`--elo 1350`) picks the robot's.
- **How a move is carried out:** each robot move is split into steps (`src/game/physical.py`). A capture goes to a
  bowl beside the board first. Castling moves the king, then the rook (FIDE 4.4). En passant and promotion are
  handled.
- **With `--executor robot`:** the arm does the king's moves; every other step is printed for a person.
- **Caveat:** the king checkpoint only ever saw the king alone on the board.

The road to full games, as in Kripner's blog:

1. **Every piece type** ([#6](https://github.com/flhkl1/chess-bot/issues/6)). Scripted motion above the board, from
   Kripner's planner (`chess/real/phases.py`, which already has grasp heights for every piece type), plus a learned
   pick and place, trained on our demos.
2. **Reading your move from the overhead camera** ([#7](https://github.com/flhkl1/chess-bot/issues/7)), part of the
   piece-recognition subproject ([#9](https://github.com/flhkl1/chess-bot/issues/9)). A small
   per-square classifier (empty / white / black / covered by the arm) and the legal move that explains the change.

## Subprojects

Everything the team is building, with where to read about it, its headline result and its slide deck.
Slide decks (feh) are all listed in [docs/PRESENTATIONS.md](docs/PRESENTATIONS.md), with the command to open and to regenerate each.
Every number below is quoted from [RESULTS.md](RESULTS.md).

**Merged into main**

| Subproject (issues, PRs) | Goal | Headline result | README | Presentation |
|---|---|---|---|---|
| Piece recognition: BoardNet + ViT, real photos, multiset ([#9](https://github.com/flhkl1/chess-bot/issues/9), [#16](https://github.com/flhkl1/chess-bot/issues/16); PR #10, #17) | name every piece on all 64 squares from the cameras | multiset ViT-S: 99.1% of squares right on 1,906 held-out video frames, 99.7% on ChessReD2K, 87.2% on ChessQ fully automatic ([entry](RESULTS.md)); overhead views (65-91 deg) remain weak (3% exact boards on Fenit) | [subprojects/piece-recognition/README.md](subprojects/piece-recognition/README.md) | stress and multiset decks (local-only), [list](docs/PRESENTATIONS.md) |
| Overhead / Kripner king test ([#13](https://github.com/flhkl1/chess-bot/issues/13); PR #18) | can the pipeline read a move from the robot's overhead camera | occupancy-based move reading 99.2% when both squares are clear of the arm; king type recall only 5.8% | [piece-recognition README](subprojects/piece-recognition/README.md) | overhead deck (local-only), [list](docs/PRESENTATIONS.md) |
| Rules layer / move reader ([#7](https://github.com/flhkl1/chess-bot/issues/7)) | turn per-square reads into the legal move a person played | top-1 move accuracy 84.0% (93.1% on validated frames) on YunkerChess test | [piece-recognition README](subprojects/piece-recognition/README.md) | rules deck (local-only), [list](docs/PRESENTATIONS.md) |
| Dataset folder ([#22](https://github.com/flhkl1/chess-bot/issues/22); PR #26) | every labelled photo in one folder | 17,091 images in 7 manifests | [dataset/README.md](dataset/README.md) | none |
| Wrist probe and uncertainty ([#21](https://github.com/flhkl1/chess-bot/issues/21); PR #25) | calibrated per-square uncertainty, then a second look with the wrist camera | fitted temperature brings ECE on occupied squares to 0.013 (video) and 0.003 (ChessReD); calibration does not transfer to a new set (Fenit) | [src/pieces/probe/README.md](src/pieces/probe/README.md) | [results/pieces/probe/feh/](results/pieces/probe/feh/) |
| Wrist camera module (PR #30) | shared wrist-camera model (intrinsics, FK pose) for #21 and #28 | module only, no result | [src/robot/wrist_cam.py](src/robot/wrist_cam.py) | none |
| Camera placement: overhead camera algorithm and diagonal camera pose ([#20](https://github.com/flhkl1/chess-bot/issues/20); PR #23 and the overhead-pose PR) | where to put the two cameras for any board size, border and arm | `overhead_pose()` keeps Kripner's overhead view but fits the whole board with border (6 square sizes x 4 borders x 3 arms validated, 0 squares hidden by the parked arm); diagonal camera beyond the far-right corner, 45 deg | [src/pieces/camera/README.md](src/pieces/camera/README.md) | [results/pieces/camera/feh/](results/pieces/camera/feh/) |
| Arm choice ([#31](https://github.com/flhkl1/chess-bot/issues/31); PR #34) | which modified SO-101 reaches a bigger board | Extended SO-101 (+99 mm total link length); 6-DoF elbow-roll does not reach further; build a 45 mm board; 57 mm is not workable | [src/robot/arms/README.md](src/robot/arms/README.md) | [results/arm_choice/feh/](results/arm_choice/feh/) |
| Print kit ([#32](https://github.com/flhkl1/chess-bot/issues/32); PR #36, #41, #43) | everything to print the Extended SO-101 at Supernode | two new printed parts; about 6 h and under 200 g of PLA per arm; extended leader required; nothing test-printed yet | [hardware/so101_extended_print/README.md](hardware/so101_extended_print/README.md) | [results/print_kit/feh/](results/print_kit/feh/) |
| Board geometry from two cameras ([#35](https://github.com/flhkl1/chess-bot/issues/35); PR #37) | board pose and square size in the robot frame | Monte Carlo, ideal calibration: median corner error 1.08 mm with two views vs 1.22 (overhead only) and 1.74 (diagonal only) | [docs/board_geometry.md](docs/board_geometry.md) | [results/board_geometry/feh/](results/board_geometry/feh/) |
| Original robot and policy pipeline ([#1](https://github.com/flhkl1/chess-bot/pull/1); open issues #2-#8) | run the pi0.5 king checkpoint on the arm and play chess | works in sim; not yet run on hardware (see the status table at the top) | this README, [src/policy/README.md](src/policy/README.md) | none |
| Ideas parking lot | later ideas | none | [IDEAS.md](IDEAS.md) | none |

**In progress** (their agents add their own README links; status as of 2026-11-17)

| Subproject | Goal | Status | Branch / PR | Presentation |
|---|---|---|---|---|
| YOLO models | board pose and piece detection, scored against the ViT-S | open | `yolo`, PR #19 | deck builder exists, not built yet |
| Overhead-fix ViT run | elevation-scaled upright crop plus samryan18 overhead photos | open | `f-run`, PR #24 | adds slide 08 to the overhead deck |
| IK-only chess player, sim ([#28](https://github.com/flhkl1/chess-bot/issues/28)) | no learned policy: IK with collision-checked paths | open, work in progress | `ik-chess`, PR #33 (`ik_chess/README.md` on that branch) | planned |
| IK-only chess player, real arm | real-robot runner and safety layer | open | `ik-real`, PR #38 (`ik_chess/docs/REAL_ROBOT.md` on that branch) | none yet |
| Data harvest from video ([#27](https://github.com/flhkl1/chess-bot/issues/27)) | labelled real frames from online video, label tool | open | `harvest` PR #29, `harvest-scale` PR #42 (`tools/label_ui/README.md`, `src/pieces/harvest/README.md`) | local-only decks, [list](docs/PRESENTATIONS.md) |
| 57 mm reach + statics/FEA | can a 57 mm board work, and does the base stay put | open | `arm-57mm`, PR #44 | none yet |
| pi0.5 retrain for the extended arm ([#39](https://github.com/flhkl1/chess-bot/issues/39)) | new-arm sim demos and fine-tune | open | `pi05-extended`, PR #40 | none yet |
| Knocked-over piece recovery, FIDE Art. 7.4 ([#83](https://github.com/flhkl1/chess-bot/issues/83)) | restore displaced or toppled pieces on the robot's own time; compare IK with pose estimation against a VLA | planned (skeleton only) | [subprojects/knocked-piece-recovery/README.md](subprojects/knocked-piece-recovery/README.md) | none yet |
| IK engine teaches the VLA ([#91](https://github.com/flhkl1/chess-bot/issues/91)) | record the IK player's autonomous, FIDE-checked moves (sim, then real) as pi0.5 training data, with a conservative servo-heat duty cycle | spec | [subprojects/ik-teaches-vla/README.md](subprojects/ik-teaches-vla/README.md) | none yet |

Related: the arm choice leads to the print kit and the 57 mm study; the camera placement feeds the board geometry and the wrist probe; the piece-recognition
models feed the rules layer. Check the links in this README with `python tools/check_readme_links.py`.

## Contributing

Every piece of work has a GitHub issue and a bead (`bd`); see [CONTRIBUTING.md](CONTRIBUTING.md) for the rules (bd workflow, commits, PR labels, `dibs`, worktrees, safety).

## Layout

| Path | What |
|---|---|
| `src/robot/` | run the policy (`run_policy.py`), robots (`robots.py`), joint units (`joint_bridge.py`), calibration (`calib_charuco.py`, `check_setup.py`) |
| `src/policy/` | training notebook, demo recording and preparation, simulated demo collection, moved-board eval |
| `src/game/` | chess against the robot (`play_chess.py`, `physical.py`; `pychess.py` keeps python-chess apart from Kripner's `chess` package) |
| `src/board`, `src/classifier`, `src/data`, `src/eval`, `src/sim` | the perception and moved-board research (`RESULTS.md`) |
| `calib/` | ChArUco PDFs, our camera intrinsics, our arm calibrations (`calib/lerobot/`) |
| `subprojects/piece-recognition/` | open subproject: identify every piece on the board from the cameras ([#9](https://github.com/flhkl1/chess-bot/issues/9), PR #10) |
| `third_party/vla-chess` | Kripner's code at commit `0990d84d4a39` (cloned by setup, not in git) |
| `RESULTS.md`, `PLAN.md` | every measured number; the original 3-week plan |
