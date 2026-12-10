# Chess robot on an SO-101

![Timelapse of Dec 10 on the roof, 06:30 to 09:50 PST, from Jack's Twitch broadcasts: the sunrise, then both games against a person, with every long-arm move and every human move shown in detail and the second half of each game slowed down](docs/timelapse_20261210.gif)

> Chess clocks removed 2026-12-05 at the user's request: the robot presses no clock and the sim has none. Mentions of clocks below are historical (kept as the record of earlier results) unless a section says otherwise.

An SO-101 arm that moves chess pieces from text commands ("Move the king to b3"), and plays chess against you.
It builds on Kripner's SO-101 chess robot ([blog](https://www.kripner.com/posts/chess-robot),
[code](https://github.com/Kripner/vla-chess), [real demos](https://huggingface.co/datasets/Kripi/so101-chess-king-moves-real)).

| What | Status (2026-11-18; each row links its evidence) |
|---|---|
| Simulator (Kripner's MuJoCo twin of his station) | works, on Linux and Mac |
| Robot | **long SO-101 follower (+140/+150 mm) with a stock leader**, for 57 mm boards with borders up to 51 mm. Designed, checked in simulation and by finite elements ([RESULTS.md](RESULTS.md), [docs/STRUCTURAL_VERIFICATION.md](docs/STRUCTURAL_VERIFICATION.md), [docs/LEADER_STOCK.md](docs/LEADER_STOCK.md)). **Nothing printed or built yet** ([#32](https://github.com/flhkl1/chess-bot/issues/32), [#4](https://github.com/flhkl1/chess-bot/issues/4)) |
| IK-only chess player ([#28](https://github.com/flhkl1/chess-bot/issues/28)) | simulator player with castling, captures, clock press and a FIDE arbiter, on branch `ik-chess` (PR #33, draft, **not in main**). **Never run on hardware.** Open: reach failures found by the piece-set study ([#113](https://github.com/flhkl1/chess-bot/issues/113)), retry evals ([#88](https://github.com/flhkl1/chess-bot/issues/88)) |
| π0.5 | `pi05_king_reach_v1` is stock-arm, sim-only, **no success rate**; its issues [#2](https://github.com/flhkl1/chess-bot/issues/2) and [#3](https://github.com/flhkl1/chess-bot/issues/3) are closed as superseded. The long-arm retrain ([#39](https://github.com/flhkl1/chess-bot/issues/39), PR #40) has a scripted-expert dataset and its Colab training is **approved and running** (no result yet) |
| Perception | multiset ViT-S, 99.1% of squares on 1,906 held-out video frames; **overhead king recall is weak (14.0% on Kripner frames)** ([#9](https://github.com/flhkl1/chess-bot/issues/9), [#13](https://github.com/flhkl1/chess-bot/issues/13)). More data and backbones in progress ([#58](https://github.com/flhkl1/chess-bot/issues/58), [#59](https://github.com/flhkl1/chess-bot/issues/59), [#27](https://github.com/flhkl1/chess-bot/issues/27)) |
| Playing chess | Stockfish + rules work, and the legal-move reader gets 84.0% top-1 on held-out videos ([#7](https://github.com/flhkl1/chess-bot/issues/7)); the robot's non-king moves are still done by a person until the IK player runs on the arm ([#6](https://github.com/flhkl1/chess-bot/issues/6)) |

**The plan in one line:** build the long follower and run the IK-only player on it (every square at <= 15 degrees tilt),
retrain π0.5 for the long arm, then let the IK engine collect the demonstrations that teach the VLA ([#91](https://github.com/flhkl1/chess-bot/issues/91)).
The original plan, copying Kripner's stock setup, is the `pi05_king_reach_v1` path described in sections 2 to 6.

---

## How the robot plays one game (the algorithm)

The plan for the demo: one game, without the extras. **Most steps are not built yet.** Under each step, *Open* and *Closed* link its GitHub issues and PRs. Steps marked *(added)* come from the rest of our plan; the others are the core loop.

**Before the game, once per board and set** *(added)*

- **Calibrate.** The arm, the cameras' lenses, and the setup lined up with the simulator (section 4).  
  Open: [#4](https://github.com/flhkl1/chess-bot/issues/4). Closed: [#8](https://github.com/flhkl1/chess-bot/issues/8), [#143](https://github.com/flhkl1/chess-bot/issues/143), [PR #148](https://github.com/flhkl1/chess-bot/pull/148), [PR #327](https://github.com/flhkl1/chess-bot/pull/327), [PR #329](https://github.com/flhkl1/chess-bot/pull/329).
- **Find and measure the board.** The board's pose in the robot frame from the two calibrated cameras, the board and piece sizes, and the measured board surface.  
  Open: [#35](https://github.com/flhkl1/chess-bot/issues/35), [#90](https://github.com/flhkl1/chess-bot/issues/90), [#146](https://github.com/flhkl1/chess-bot/issues/146), [PR #201](https://github.com/flhkl1/chess-bot/pull/201). Closed: [#5](https://github.com/flhkl1/chess-bot/issues/5), [PR #37](https://github.com/flhkl1/chess-bot/pull/37), [PR #98](https://github.com/flhkl1/chess-bot/pull/98), [PR #120](https://github.com/flhkl1/chess-bot/pull/120), [PR #122](https://github.com/flhkl1/chess-bot/pull/122), [PR #156](https://github.com/flhkl1/chess-bot/pull/156) (not merged), [#170](https://github.com/flhkl1/chess-bot/issues/170), [PR #281](https://github.com/flhkl1/chess-bot/pull/281).
- **Learn the set from its starting position.** Planned and under test, not decided (bead cb-9r03; the two-photo fine-tune from chesscog is bead cb-nza0).  
  Open: [PR #346](https://github.com/flhkl1/chess-bot/pull/346). Closed: [#14](https://github.com/flhkl1/chess-bot/issues/14), [PR #290](https://github.com/flhkl1/chess-bot/pull/290).
- **Start from the rest pose.** Facing forward, folded on its stops, never sideways.  
  Open: [#141](https://github.com/flhkl1/chess-bot/issues/141), [PR #319](https://github.com/flhkl1/chess-bot/pull/319). Closed: [#68](https://github.com/flhkl1/chess-bot/issues/68), [PR #70](https://github.com/flhkl1/chess-bot/pull/70), [PR #95](https://github.com/flhkl1/chess-bot/pull/95), [PR #100](https://github.com/flhkl1/chess-bot/pull/100), [PR #215](https://github.com/flhkl1/chess-bot/pull/215).

**While the robot plays (or sets up the board)**

1. **Look.** The overhead camera reads the board: which piece is on each square, plus anything lying down, stacked, or off the board.  
  Open: [#9](https://github.com/flhkl1/chess-bot/issues/9), [#13](https://github.com/flhkl1/chess-bot/issues/13), [#16](https://github.com/flhkl1/chess-bot/issues/16), [#27](https://github.com/flhkl1/chess-bot/issues/27), [#59](https://github.com/flhkl1/chess-bot/issues/59), [#83](https://github.com/flhkl1/chess-bot/issues/83), [#105](https://github.com/flhkl1/chess-bot/issues/105). Closed: [PR #18](https://github.com/flhkl1/chess-bot/pull/18), [PR #19](https://github.com/flhkl1/chess-bot/pull/19), [#20](https://github.com/flhkl1/chess-bot/issues/20), [PR #57](https://github.com/flhkl1/chess-bot/pull/57), [#58](https://github.com/flhkl1/chess-bot/issues/58), [PR #125](https://github.com/flhkl1/chess-bot/pull/125), [PR #173](https://github.com/flhkl1/chess-bot/pull/173), [PR #174](https://github.com/flhkl1/chess-bot/pull/174), [PR #269](https://github.com/flhkl1/chess-bot/pull/269), [PR #275](https://github.com/flhkl1/chess-bot/pull/275), [PR #284](https://github.com/flhkl1/chess-bot/pull/284), [PR #286](https://github.com/flhkl1/chess-bot/pull/286), [PR #308](https://github.com/flhkl1/chess-bot/pull/308), [PR #317](https://github.com/flhkl1/chess-bot/pull/317).
    - *(added)* **Close look.** When the overhead read is unsure about a square, the wrist camera takes a close look. The reader stays prior-free: no legality or typical-position prior.  
  Open: [#21](https://github.com/flhkl1/chess-bot/issues/21), [PR #340](https://github.com/flhkl1/chess-bot/pull/340). Closed: [PR #25](https://github.com/flhkl1/chess-bot/pull/25), [PR #30](https://github.com/flhkl1/chess-bot/pull/30), [PR #175](https://github.com/flhkl1/chess-bot/pull/175), [#207](https://github.com/flhkl1/chess-bot/issues/207), [#254](https://github.com/flhkl1/chess-bot/issues/254).
2. **Choose the goal.** During setup, the goal is the starting position. During a game, Stockfish picks the robot's next move.  
  Open: [#349](https://github.com/flhkl1/chess-bot/issues/349).
3. **Break it into commands.** The planner turns the goal into one command at a time, like "move the knight from g1 to f3" or "put a white knight on g1." If something is already wrong (a toppled or misplaced piece), the fix comes first.  
  Open: [#83](https://github.com/flhkl1/chess-bot/issues/83), [#112](https://github.com/flhkl1/chess-bot/issues/112), [#128](https://github.com/flhkl1/chess-bot/issues/128). Closed: [PR #84](https://github.com/flhkl1/chess-bot/pull/84).
    - *(added)* **Special moves and captures.** A capture first moves the captured piece off the board, into an orderly row beside it (no bin). Castling moves the king, then the rook (FIDE 4.4); en passant and promotion are split into commands the same way. A piece standing off-centre is planned at its measured position, and re-centred only on the robot's own move (FIDE 4.2.1).  
  Open: [#81](https://github.com/flhkl1/chess-bot/issues/81), [#292](https://github.com/flhkl1/chess-bot/issues/292), [PR #293](https://github.com/flhkl1/chess-bot/pull/293), [#324](https://github.com/flhkl1/chess-bot/issues/324). Closed: [PR #82](https://github.com/flhkl1/chess-bot/pull/82), [#89](https://github.com/flhkl1/chess-bot/issues/89), [PR #103](https://github.com/flhkl1/chess-bot/pull/103), [PR #241](https://github.com/flhkl1/chess-bot/pull/241).
4. **Check the piece.** Perception decides whether the piece the command needs is clean (upright, on its square, alone) or messy (lying down, stacked, off the grid, or in the pile).  
  Open: [#83](https://github.com/flhkl1/chess-bot/issues/83), [#112](https://github.com/flhkl1/chess-bot/issues/112), [#128](https://github.com/flhkl1/chess-bot/issues/128), [#336](https://github.com/flhkl1/chess-bot/issues/336).
5. **Clean piece: IK does the whole move.** The scripted controller picks the piece up and places it precisely. Skip to step 10.  
  Open: [#6](https://github.com/flhkl1/chess-bot/issues/6), [#28](https://github.com/flhkl1/chess-bot/issues/28), [#109](https://github.com/flhkl1/chess-bot/issues/109), [#142](https://github.com/flhkl1/chess-bot/issues/142), [#167](https://github.com/flhkl1/chess-bot/issues/167), [#192](https://github.com/flhkl1/chess-bot/issues/192), [PR #217](https://github.com/flhkl1/chess-bot/pull/217), [#221](https://github.com/flhkl1/chess-bot/issues/221), [#232](https://github.com/flhkl1/chess-bot/issues/232), [PR #299](https://github.com/flhkl1/chess-bot/pull/299), [#303](https://github.com/flhkl1/chess-bot/issues/303), [PR #307](https://github.com/flhkl1/chess-bot/pull/307), [#342](https://github.com/flhkl1/chess-bot/issues/342), [#345](https://github.com/flhkl1/chess-bot/issues/345). Closed: [PR #33](https://github.com/flhkl1/chess-bot/pull/33) (not merged), [PR #38](https://github.com/flhkl1/chess-bot/pull/38) (not merged), [#108](https://github.com/flhkl1/chess-bot/issues/108), [#111](https://github.com/flhkl1/chess-bot/issues/111), [#113](https://github.com/flhkl1/chess-bot/issues/113), [PR #250](https://github.com/flhkl1/chess-bot/pull/250).
    - *(added)* **Plan in the twin first.** The planner plans each move in a simulated twin of the real board, and the arm runs that plan.  
  Open: [#330](https://github.com/flhkl1/chess-bot/issues/330), [PR #344](https://github.com/flhkl1/chess-bot/pull/344). Closed: [PR #333](https://github.com/flhkl1/chess-bot/pull/333), [PR #339](https://github.com/flhkl1/chess-bot/pull/339).
6. **Messy piece: the VLA picks it up.** The π0.5 policy gets the camera images plus the command, e.g. "pick up a white knight." It finds the piece in the clutter, grasps it, and stands it upright in the gripper.  
  Open: [#39](https://github.com/flhkl1/chess-bot/issues/39), [#83](https://github.com/flhkl1/chess-bot/issues/83), [#91](https://github.com/flhkl1/chess-bot/issues/91). Closed: [PR #1](https://github.com/flhkl1/chess-bot/pull/1), [#3](https://github.com/flhkl1/chess-bot/issues/3), [PR #40](https://github.com/flhkl1/chess-bot/pull/40) (not merged), [PR #92](https://github.com/flhkl1/chess-bot/pull/92), [PR #165](https://github.com/flhkl1/chess-bot/pull/165) (not merged), [PR #242](https://github.com/flhkl1/chess-bot/pull/242), [PR #243](https://github.com/flhkl1/chess-bot/pull/243).
7. **Handoff pose.** The VLA stops at a fixed hover pose above the pile with the piece held upright. Every VLA demo ends in this same pose, so IK always knows where the piece starts.  
  *No issue or PR yet.*
8. **Grasp check.** The wrist camera confirms the piece type, color, and that it's upright. The gripper's opening width confirms it's holding something. If the check fails, the robot drops the piece back on the pile and tries again from step 6.  
  Open: [#234](https://github.com/flhkl1/chess-bot/issues/234), [PR #235](https://github.com/flhkl1/chess-bot/pull/235), [#255](https://github.com/flhkl1/chess-bot/issues/255), [#297](https://github.com/flhkl1/chess-bot/issues/297), [PR #309](https://github.com/flhkl1/chess-bot/pull/309), [#321](https://github.com/flhkl1/chess-bot/issues/321). Closed: [PR #30](https://github.com/flhkl1/chess-bot/pull/30), [PR #273](https://github.com/flhkl1/chess-bot/pull/273), [PR #311](https://github.com/flhkl1/chess-bot/pull/311).
9. **IK places it.** The scripted controller carries the piece from the hover pose to the target square and sets it down.  
  Open: [#192](https://github.com/flhkl1/chess-bot/issues/192), [PR #201](https://github.com/flhkl1/chess-bot/pull/201), [PR #217](https://github.com/flhkl1/chess-bot/pull/217), [#232](https://github.com/flhkl1/chess-bot/issues/232), [#259](https://github.com/flhkl1/chess-bot/issues/259), [PR #299](https://github.com/flhkl1/chess-bot/pull/299), [#322](https://github.com/flhkl1/chess-bot/issues/322), [PR #325](https://github.com/flhkl1/chess-bot/pull/325), [PR #338](https://github.com/flhkl1/chess-bot/pull/338). Closed: [#239](https://github.com/flhkl1/chess-bot/issues/239), [PR #253](https://github.com/flhkl1/chess-bot/pull/253).
10. **Verify.** The overhead camera checks the square. If it's right, go on to the next command.  
  Open: [#112](https://github.com/flhkl1/chess-bot/issues/112), [#272](https://github.com/flhkl1/chess-bot/issues/272), [#301](https://github.com/flhkl1/chess-bot/issues/301), [#334](https://github.com/flhkl1/chess-bot/issues/334).
    - *(added)* **Press the clock and rest.** In a game, once the robot's move is done, it presses its clock and goes back to the rest pose.  
  Open: [PR #319](https://github.com/flhkl1/chess-bot/pull/319), [PR #325](https://github.com/flhkl1/chess-bot/pull/325). Closed: [#101](https://github.com/flhkl1/chess-bot/issues/101), [PR #102](https://github.com/flhkl1/chess-bot/pull/102), [#205](https://github.com/flhkl1/chess-bot/issues/205), [PR #210](https://github.com/flhkl1/chess-bot/pull/210), [#237](https://github.com/flhkl1/chess-bot/issues/237), [PR #240](https://github.com/flhkl1/chess-bot/pull/240), [#256](https://github.com/flhkl1/chess-bot/issues/256), [#257](https://github.com/flhkl1/chess-bot/issues/257), [PR #266](https://github.com/flhkl1/chess-bot/pull/266).
11. **Retry or ask for help.** If it's wrong, the planner sends the command again. After 2–3 failures on the same piece, the robot asks a person.  
  Open: [#83](https://github.com/flhkl1/chess-bot/issues/83), [#321](https://github.com/flhkl1/chess-bot/issues/321), [#337](https://github.com/flhkl1/chess-bot/issues/337). Closed: [#88](https://github.com/flhkl1/chess-bot/issues/88), [PR #250](https://github.com/flhkl1/chess-bot/pull/250).
12. **Wait for the opponent.** In a game, the camera watches the board and pauses the arm whenever a hand is over it. When the human finishes, the legal-move reader works out which move they made, and the loop starts again at step 1.  
  Open: [#7](https://github.com/flhkl1/chess-bot/issues/7), [#13](https://github.com/flhkl1/chess-bot/issues/13), [#350](https://github.com/flhkl1/chess-bot/issues/350). Closed: [PR #18](https://github.com/flhkl1/chess-bot/pull/18).
    - *(added)* The board read itself stays prior-free: the legal-move reader only names the move that explains the change between two reads. If no legal move explains it, the robot takes a close look or asks a person.

**Always on** *(added)*: the motor-protection guards and safe connect, the joint soft limits, the base hold-down against tipping, and the log-only drift warning.  
  Open: [#61](https://github.com/flhkl1/chess-bot/issues/61), [#300](https://github.com/flhkl1/chess-bot/issues/300), [PR #320](https://github.com/flhkl1/chess-bot/pull/320). Closed: [PR #38](https://github.com/flhkl1/chess-bot/pull/38) (not merged), [PR #121](https://github.com/flhkl1/chess-bot/pull/121), [#143](https://github.com/flhkl1/chess-bot/issues/143), [PR #148](https://github.com/flhkl1/chess-bot/pull/148), [PR #212](https://github.com/flhkl1/chess-bot/pull/212).

**How the VLA learns steps 6–7**

1. **Make a mess.** Dump the pieces in a pile, and also knock over or stack pieces on a partly set-up board.  
  Open: [#83](https://github.com/flhkl1/chess-bot/issues/83), [#91](https://github.com/flhkl1/chess-bot/issues/91).
2. **Teleoperate the pickups.** Record one episode per command: grasp the requested piece, stand it upright, end at the hover pose. On purpose, include hard cases: pieces lying down, knights, buried pieces. (Long arm: only through `teleop_long.py`; see AGENTS.md.)  
  Closed: [#75](https://github.com/flhkl1/chess-bot/issues/75), [PR #80](https://github.com/flhkl1/chess-bot/pull/80), [PR #86](https://github.com/flhkl1/chess-bot/pull/86), [PR #93](https://github.com/flhkl1/chess-bot/pull/93), [PR #94](https://github.com/flhkl1/chess-bot/pull/94), [PR #152](https://github.com/flhkl1/chess-bot/pull/152), [PR #163](https://github.com/flhkl1/chess-bot/pull/163) (not merged).
3. **Let IK do the placing during collection.** After each recorded pickup, IK places the piece. Collecting data then sets up the board as it goes, and the pile changes naturally from crowded to sparse.  
  Open: [#91](https://github.com/flhkl1/chess-bot/issues/91). Closed: [PR #92](https://github.com/flhkl1/chess-bot/pull/92), [PR #165](https://github.com/flhkl1/chess-bot/pull/165) (not merged), [PR #242](https://github.com/flhkl1/chess-bot/pull/242).
4. **Train ACT first.** It takes about an hour and checks that recording and replay work end to end.  
  Closed: [PR #163](https://github.com/flhkl1/chess-bot/pull/163) (not merged), [PR #164](https://github.com/flhkl1/chess-bot/pull/164) (not merged), [PR #244](https://github.com/flhkl1/chess-bot/pull/244), [PR #252](https://github.com/flhkl1/chess-bot/pull/252).
5. **Fine-tune π0.5.** Do a full fine-tune on the A100 80 GB.  
  Open: [#39](https://github.com/flhkl1/chess-bot/issues/39). Closed: [#3](https://github.com/flhkl1/chess-bot/issues/3), [PR #40](https://github.com/flhkl1/chess-bot/pull/40) (not merged), [PR #243](https://github.com/flhkl1/chess-bot/pull/243).
6. **Serve it.** Run the policy on the A100 machine. The robot laptop sends it camera frames and gets actions back.  
  *No issue or PR yet.*

**Future TODOs (not in the demo yet)**

- **Simul:** 8 boards on a rail, the B-wood design.  
  Open: [#202](https://github.com/flhkl1/chess-bot/issues/202). Closed: [PR #203](https://github.com/flhkl1/chess-bot/pull/203).
- **Talking with the player** (verbal and non-verbal, as in OpenChessRobot) and **game review in plain language**: flag the moves where Stockfish's evaluation drops by more than about 1.5 pawns, and have a language model explain the better line in one or two sentences.  
  Open: [#348](https://github.com/flhkl1/chess-bot/issues/348).
- **Difficulty from the player's moves:** estimate their rating against Stockfish as the game goes, play human-like moves at that level with Maia, and offer an easy mode at the start. Never judge from looks.  
  Open: [#349](https://github.com/flhkl1/chess-bot/issues/349).
- **Hand pause** (step 12): pause the arm while a hand is over the board. Not built yet.  
  Open: [#350](https://github.com/flhkl1/chess-bot/issues/350).
- **Bughouse:** two SO-101s play on the same team and talk to each other ("I need a knight!", "Wait!"). Captured pieces go beside the partner's board, and the partner drops them back in.  
  Open: [#352](https://github.com/flhkl1/chess-bot/issues/352).
- **Automated sim-to-real calibration (for VLAs):** a few automatic calibration moves; several cameras measure where the real arm ends up, the simulator replays the same commands, and the learned difference is used in VLA training in sim, to correct commands at run time, and to re-calibrate when drift grows.  
  Open: [#354](https://github.com/flhkl1/chess-bot/issues/354).
- **Touch at the fingertips:** thin tactile skins that sense contact, grip force and slip, for the grasp check, slip handling and as a VLA input.  
  Open: [#355](https://github.com/flhkl1/chess-bot/issues/355).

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

> [!NOTE]
> This section is the **Kripner (stock arm, 30.9 mm squares)** setup that `pi05_king_reach_v1` needs. Our target robot is the long follower on 57 mm boards:
> see [src/robot/arms/README.md](src/robot/arms/README.md), [hardware/so101_long_print/README.md](hardware/so101_long_print/README.md) and the Subprojects section below.
> Measuring our own board is [#5](https://github.com/flhkl1/chess-bot/issues/5).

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
Numbers are quoted from [RESULTS.md](RESULTS.md) (index at its top) or, for work not yet in main, from the progress comment of the linked PR or issue.
Triage of every open issue and PR: 2026-11-18, see the issue comments headed "Triage 2026-11-18".

**Merged into main**

| Subproject (issues, PRs) | Goal | Headline result | README | Presentation |
|---|---|---|---|---|
| Piece recognition: BoardNet + ViT, real photos, multiset ([#9](https://github.com/flhkl1/chess-bot/issues/9), [#16](https://github.com/flhkl1/chess-bot/issues/16); PR #10, #17) | name every piece on all 64 squares from the cameras | multiset ViT-S: 99.1% of squares right on 1,906 held-out video frames, 99.7% on ChessReD2K, 87.2% on ChessQ fully automatic ([entry](RESULTS.md)); overhead views (65-91 deg) remain weak (Fenit 65-91 deg: 4 of 37 boards exact and 72.6% piece type after the F run, PR #24) | [subprojects/piece-recognition/README.md](subprojects/piece-recognition/README.md) | stress and multiset decks (local-only), [list](docs/PRESENTATIONS.md) |
| Overhead / Kripner king test ([#13](https://github.com/flhkl1/chess-bot/issues/13); PR #18) | can the pipeline read a move from the robot's overhead camera | occupancy-based move reading 99.2% when both squares are clear of the arm; king type recall only 5.8%, 14.0% after the F run (elevation-scaled upright crop, PR #24); the king is still called a bishop on 56% of frames | [piece-recognition README](subprojects/piece-recognition/README.md) | overhead deck (local-only), [list](docs/PRESENTATIONS.md) |
| Rules layer / move reader ([#7](https://github.com/flhkl1/chess-bot/issues/7)) | turn per-square reads into the legal move a person played | top-1 move accuracy 84.0% (93.1% on validated frames) on YunkerChess test | [piece-recognition README](subprojects/piece-recognition/README.md) | rules deck (local-only), [list](docs/PRESENTATIONS.md) |
| Dataset folder and data scale ([#22](https://github.com/flhkl1/chess-bot/issues/22), closed; [#59](https://github.com/flhkl1/chess-bot/issues/59); PR #26, #99) | every labelled photo in one folder, then more sets and volume | 17,091 images in 7 manifests (PR #26); PR #99 adds manifests for the full ChessReD (8,722 more photos) and the Yunker/ChessFlow fills | [dataset/README.md](dataset/README.md), [dataset/DRIVE_LAYOUT.md](dataset/DRIVE_LAYOUT.md) | none |
| Wrist probe and uncertainty ([#21](https://github.com/flhkl1/chess-bot/issues/21); PR #25) | calibrated per-square uncertainty, then a second look with the wrist camera | fitted temperature brings ECE on occupied squares to 0.013 (video) and 0.003 (ChessReD); calibration does not transfer to a new set (Fenit) | [src/pieces/probe/README.md](src/pieces/probe/README.md) | [results/pieces/probe/feh/](results/pieces/probe/feh/) |
| Wrist camera module (PR #30) | shared wrist-camera model (intrinsics, FK pose) for #21 and #28 | module only, no result | [src/robot/wrist_cam.py](src/robot/wrist_cam.py) | none |
| Camera placement: overhead camera algorithm and diagonal camera pose ([#20](https://github.com/flhkl1/chess-bot/issues/20); PR #23, #57) | where to put the two cameras for any board size, border and arm | whole board plus border in frame for 72 of 72 re-validated configurations, 0 squares hidden by the parked arm; one overhead camera suffices (fused proxy 85-86% vs 74-78% overhead alone). PR #95 (custom arms and per-layout rest poses) is merged; the user mounts the camera once the arm exists | [src/pieces/camera/README.md](src/pieces/camera/README.md) | [results/pieces/camera/feh/](results/pieces/camera/feh/) |
| Arm choice and the long arm ([#31](https://github.com/flhkl1/chess-bot/issues/31), closed; PR #34, #44, #52, #62, #97) | which modified SO-101 reaches a bigger board | final **long follower +140/+150 mm**: every square at <= 15 degrees tilt on 57 mm squares with a 51 mm border, with margins for +-10 mm base error and +-1 degree yaw (RESULTS.md 2026-11-18). In the IK reach gate the stock arm is all-green to 30 mm and +50/+50 to 40 mm (PR #33 comment). The piece-set study later found open failures ([#113](https://github.com/flhkl1/chess-bot/issues/113)) | [src/robot/arms/README.md](src/robot/arms/README.md) | [results/arm_choice/feh/](results/arm_choice/feh/) |
| Structural verification ([#53](https://github.com/flhkl1/chess-bot/issues/53), closed; PR #54) | do the links break, is the arm stable, is the printed part strong enough | links do not break (shell stress 3-5 MPa at stall); a free-standing 250 x 250 x 12 plate tips, 4 corner hold-downs pass; TCP backlash budget 13 mm worst case on paper, to be measured. FDM modelled per element (shell, anisotropic layer adhesion) | [docs/STRUCTURAL_VERIFICATION.md](docs/STRUCTURAL_VERIFICATION.md) | [results/structural/feh/](results/structural/feh/) |
| Leader stays stock ([#75](https://github.com/flhkl1/chess-bot/issues/75), closed; PR #76, #78, #80, #86, #93, #94) | only the follower is long; real teleop and recording only through `teleop_long.py` / `record_long.py` | cited literature (joint-angle teleoperation does not depend on link lengths), sim replays, and a hard rule in [AGENTS.md](AGENTS.md) | [docs/LEADER_STOCK.md](docs/LEADER_STOCK.md) | [results/leader_stock/feh/](results/leader_stock/feh/) |
| Print kit ([#32](https://github.com/flhkl1/chess-bot/issues/32); PR #36, #51, #56, #63, #69, #78) | everything to print the long follower at Supernode (follower only) | final design; X1C about 12 h 14 m and 340 g of PLA for the follower; two-piece links fit the MK3S+; **nothing test-printed**; the spring-hook fix is merged (PR #115, closes [#104](https://github.com/flhkl1/chess-bot/issues/104); octagon 6 mm pins, one named spring: [Amazon B0D1N3DKYJ](https://www.amazon.com/dp/B0D1N3DKYJ), 1.2 x 12 x 70 mm, rate to be measured on arrival), but **do not print yet**: the old OrcaSlicer 3MF files still carry the old pins until new slicer files land | [hardware/so101_long_print/README.md](hardware/so101_long_print/README.md) | [results/print_kit/feh/](results/print_kit/feh/) |
| Anti-tip ([#61](https://github.com/flhkl1/chess-bot/issues/61); PR #66, #87, #79; [#71](https://github.com/flhkl1/chess-bot/issues/71)) | the long arm must never tip | design in [docs/ANTI_TIP.md](docs/ANTI_TIP.md): 4 corner M4 T-nuts or through-bolts into a solid bench, or an 18 mm ply sheet with 4 C-clamps; rear clamps, ballast and lighter links fail. Red team (PR #87) reproduces the design agent's loads (`results/antitip_redteam/`). PR #79 adds the FE of the printed base ([docs/STRUCTURAL_VERIFICATION.md](docs/STRUCTURAL_VERIFICATION.md) section 11). The 4-bolt base adapter is not designed (slots unmeasured on the real part) | [docs/ANTI_TIP.md](docs/ANTI_TIP.md) | none |
| Board geometry from two cameras ([#35](https://github.com/flhkl1/chess-bot/issues/35); PR #37) | board pose and square size in the robot frame | Monte Carlo, ideal calibration: median corner error 1.08 mm with two views vs 1.22 (overhead only) and 1.74 (diagonal only) | [docs/board_geometry.md](docs/board_geometry.md) | [results/board_geometry/feh/](results/board_geometry/feh/) |
| Beads tracker (PR #50) | every issue and PR has a bead, synced with GitHub | `tools/bd_gh_sync.py`, CI check on PR bodies | [CONTRIBUTING.md](CONTRIBUTING.md) | none |
| Original robot and policy pipeline ([#1](https://github.com/flhkl1/chess-bot/pull/1); issues [#4](https://github.com/flhkl1/chess-bot/issues/4), [#5](https://github.com/flhkl1/chess-bot/issues/5), [#6](https://github.com/flhkl1/chess-bot/issues/6), [#8](https://github.com/flhkl1/chess-bot/issues/8)) | run the pi0.5 king checkpoint on the arm and play chess | works in sim; not yet run on hardware (status table at the top); [#2](https://github.com/flhkl1/chess-bot/issues/2) and [#3](https://github.com/flhkl1/chess-bot/issues/3) closed as superseded by [#39](https://github.com/flhkl1/chess-bot/issues/39) | this README, [src/policy/README.md](src/policy/README.md) | none |
| Ideas parking lot | later ideas | none | [IDEAS.md](IDEAS.md) | none |

**Planned, not started**

| Subproject | Goal | Status | Branch / PR | Presentation |
|---|---|---|---|---|
| YOLO models | board pose and piece detection, scored against the ViT-S | open | `yolo`, PR #19 | deck builder exists, not built yet |
| Overhead-fix ViT run | elevation-scaled upright crop plus samryan18 overhead photos | open | `f-run`, PR #24 | adds slide 08 to the overhead deck |
| IK-only chess player, sim ([#28](https://github.com/flhkl1/chess-bot/issues/28)) | no learned policy: IK with collision-checked paths | open, work in progress | `ik-chess`, PR #33 (`ik_chess/README.md` on that branch) | planned |
| IK-only chess player, real arm | real-robot runner and safety layer | open | `ik-real`, PR #38 (`ik_chess/docs/REAL_ROBOT.md` on that branch) | none yet |
| Data harvest from video ([#27](https://github.com/flhkl1/chess-bot/issues/27)) | labelled real frames from online video, label tool | open | `harvest` PR #29, `harvest-scale` PR #42 (`tools/label_ui/README.md`, `src/pieces/harvest/README.md`) | local-only decks, [list](docs/PRESENTATIONS.md) |
| On-scene metrology ([#90](https://github.com/flhkl1/chess-bot/issues/90)) | the robot measures board and piece sizes (with uncertainty) from its own cameras before it plays, no manual measuring | open | `scene-metrology`, PR #98 ([docs/scene_metrology.md](docs/scene_metrology.md)) | [results/scene_metrology/feh/](results/scene_metrology/feh/) |
| 57 mm reach + statics/FEA | can a 57 mm board work, and does the base stay put | open | `arm-57mm`, PR #44 | none yet |
| Subproject | Goal | Status | README |
|---|---|---|---|
| Knocked-over piece recovery, FIDE Art. 7.4 ([#83](https://github.com/flhkl1/chess-bot/issues/83)) | restore displaced or toppled pieces on the robot's own time; compare IK with pose estimation against a VLA | skeleton only (PR #84); unowned until [#88](https://github.com/flhkl1/chess-bot/issues/88) and [#90](https://github.com/flhkl1/chess-bot/issues/90) land | [subprojects/knocked-piece-recovery/README.md](subprojects/knocked-piece-recovery/README.md) |
| IK engine teaches the VLA ([#91](https://github.com/flhkl1/chess-bot/issues/91)) | record the IK player's autonomous, FIDE-checked moves (sim, then real) as π0.5 training data, with a conservative servo-heat duty cycle | spec only (PR #92); needs a working real IK player | [subprojects/ik-teaches-vla/README.md](subprojects/ik-teaches-vla/README.md) |

**In progress, not in main** (status 2026-11-18; each row's evidence is its PR or issue)

| Subproject | Goal | Status | Branch / PR |
|---|---|---|---|
| IK-only chess player, sim ([#28](https://github.com/flhkl1/chess-bot/issues/28)) | no learned policy: IK with collision-checked paths, FIDE-style castling, clock press | draft, 775 files, conflicts with main; open work: [#88](https://github.com/flhkl1/chess-bot/issues/88) retries from the true state (arbiter TELEPORT check 2 to 0 on the scripted-failure trace; the 68 on the legacy retry evals are invalid by design; re-run evals pending), [#68](https://github.com/flhkl1/chess-bot/issues/68) rest pose (PR #70, #100 merged into `ik-chess`), motion issues [#108](https://github.com/flhkl1/chess-bot/issues/108), [#109](https://github.com/flhkl1/chess-bot/issues/109), [#111](https://github.com/flhkl1/chess-bot/issues/111), [#112](https://github.com/flhkl1/chess-bot/issues/112), reach failures [#113](https://github.com/flhkl1/chess-bot/issues/113) | `ik-chess`, PR #33 (`ik_chess/README.md` on that branch) |
| IK player, real arm | real-robot runner, safety layer, test ladder | draft, conflicts with main; not run on hardware | `ik-real`, PR #38 (`ik_chess/docs/REAL_ROBOT.md` on that branch) |
| Piece-set library ([#89](https://github.com/flhkl1/chess-bot/issues/89), closed) | does castling fail on real sets? | 11 sets; castling 66/76 ok, 8 `travel_to_clock` reach failures, not the king crown; FIDE king is 95 mm, the old 116 mm king is out of tolerance | `ik-chess` (PR #103 merged there): `docs/PIECE_SETS.md`, `results/piece_sets/feh/` |
| Scene, chess clock, springs ([#101](https://github.com/flhkl1/chess-bot/issues/101), closed; [#105](https://github.com/flhkl1/chess-bot/issues/105)) | coil springs, FIDE clock, scenery | merged into `ik-chess` (PR #102, #106); the spring-hook fit is fixed on main (PR #115, closes [#104](https://github.com/flhkl1/chess-bot/issues/104)) and its visual is in `ik-chess` (PR #116); `vision.piece_mask` fragile to lighting ([#105](https://github.com/flhkl1/chess-bot/issues/105)) | `ik-chess`: `results/ik_chess/scene/feh/` |
| FIDE arbiter ([#81](https://github.com/flhkl1/chess-bot/issues/81)) | the robot obeys the FIDE Laws physically | `arbiter.py` with 57 tests and `FIDE_COMPLIANCE.md`; conflicts with its base | `fide-arbiter`, PR #82 (into `ik-chess`) |
| On-scene metrology ([#90](https://github.com/flhkl1/chess-bot/issues/90)) | measure board and pieces from the cameras, `locate_pieces` for the periodic board check | merged into `ik-chess` (PR #98); bench over 8 sim scenes and the 11 piece sets | `ik-chess` (PR #98 merged there) |
| 3D web viewer ([#64](https://github.com/flhkl1/chess-bot/issues/64)) | smooth browser viewer for the IK sim | CI green, mergeable | `sim-viewer`, PR #65 (into `ik-chess`) |
| GPU rendering ([#107](https://github.com/flhkl1/chess-bot/issues/107)) | EGL and NVENC for sims and videos, only if at least 15% faster | profiling | `gpu-render` |
| π0.5 retrain for the long arm ([#39](https://github.com/flhkl1/chess-bot/issues/39)) | long-arm sim demos and fine-tune | scripted expert strict-good 6/8; dataset needs regeneration at the FIDE piece scale; Colab training approved by the user and running; no result yet. New Colab launches use the official `colab` CLI, and any spend needs the user's approval with a unit estimate | `pi05-extended`, PR #40 |
| YOLO models ([#9](https://github.com/flhkl1/chess-bot/issues/9)) | board pose and piece detection, scored against the ViT-S | scored on all test sets (RESULTS.md on that branch) | `yolo`, PR #19 |
| Foundation backbones ([#58](https://github.com/flhkl1/chess-bot/issues/58)) | which pretrained trunk generalises to unseen sets | val per-square 99.54% (DINOv2-B) to 95.87% (ConvNeXt-V2-B); unseen-set evals pending | `backbones`, PR #96 |
| Data harvest from video ([#27](https://github.com/flhkl1/chess-bot/issues/27)) | labelled real frames from online video, label tool | PR #42 (harvest at scale: `src/pieces/harvest/`, `tools/label_ui/`) is merged into main; PR #29 (first harvest) is still open. 944 validated frames from 10 sets as of the last count, about 5% of the 20,000-frame goal | `harvest` PR #29 (open); `harvest-scale` merged |

Related: the arm choice leads to the structural study, the print kit and the anti-tip design; the camera placement feeds the board geometry, the metrology and the wrist probe; the piece-recognition
models feed the rules layer and the arbiter. Check the links in this README with `python tools/check_readme_links.py`.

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
