# The leader arm stays stock (issue [#75](https://github.com/flhkl1/chess-bot/issues/75))

**Decision (user, 2026-11-18):** the SO-101 LEADER (the arm the operator moves) stays STOCK. Only the FOLLOWER is the long arm
(upper arm +140 mm, forearm +150 mm, `ext:140,150`). Condition: "Keep it stock but please make sure there's several clear
examples showing this working with papers cited". This page is that evidence.

**Why.** The lengthened leader failed the structural FE even with standing prints: it was good for only about 10-14 N of hand force at
the far pose and needed its own spring and anchoring ([`STRUCTURAL_VERIFICATION.md`](STRUCTURAL_VERIFICATION.md) rows 10-11c, PR #74).
**Why it works.** LeRobot teleoperation reads the leader's joint ANGLES and sends them as the follower's goal positions
(`so_leader` returns `{motor}.pos` in calibrated degrees, `so_follower.send_action` writes them as goal positions). Link lengths never
enter. The follower's tool tip simply goes about 1.8 times as far as the leader's.

Everything below is reproducible from `src/robot/arms/leader_stock/` (commands at the end). Deck: `results/leader_stock/feh/`.

## 1. Literature: leaders that are smaller than (or scaled copies of) the follower, driving it in joint space

Every quote below was found verbatim in the paper's PDF text (arXiv PDFs fetched 2026-11-18; quotes may lose hyphenation at line breaks).
Titles and author lists were checked on the arXiv abstract pages of all seven. Venues are given only where the arXiv page or the paper states them; the rest are arXiv preprints.

| # | System | Leader vs follower | Size difference |
|---|---|---|---|
| 1 | ALOHA | WidowX leader, ViperX follower, direct joint-space mapping | follower reach 750 mm (paper); leader ~650 mm (Trossen page): the leader is ~13 % shorter |
| 2 | ALOHA 2 | smaller WidowX leaders, ViperX followers | "smaller", no numbers |
| 3 | AirExo | exoskeleton at 80 % of the robot, joint-level mapping with a per-joint gain | **80 % of the robot's size** (explicit) |
| 4 | GELLO | small-scale replica of UR5 / Franka / xArm, joint command | scaled, ratio not stated |
| 5 | FACTR | scaled-down kinematically equivalent leader, joint-space mirroring | scaled, ratio not stated |
| 6 | PAPRLE | scaled replicas of PAPRAS / UR5 / Unitree G1 arm as puppeteers | scaled, ratio not stated |
| 7 | Sujit et al. | GELLO with force; leader DH parameters a scaled version of the follower's | scaled |

**1. ALOHA.** Tony Z. Zhao, Vikash Kumar, Sergey Levine, Chelsea Finn. *Learning Fine-Grained Bimanual Manipulation with Low-Cost Hardware.*
Robotics: Science and Systems (RSS) 2023 (the arXiv page lists no venue; RSS 2023 is from the project's own citation). arXiv:2304.13705. <https://arxiv.org/abs/2304.13705>
- "we use direct joint-space mapping from a smaller robot, WidowX"
- "whose joints are synchronized with the larger ViperX"
- "Joint space mapping, on the other hand, guarantees high-bandwidth control within the joint limits"
- "The weight of the leader robot prevents the user from moving too fast" (relevant to the hand-effort point below)
- Size: the paper's Fig. 3 lists the ViperX follower as "Reach 750mm Span 1500mm". It gives no WidowX numbers; the leader's reach of 650 mm
  is from the vendor's WidowX 250 page <https://www.trossenrobotics.com/widowx-250> (that page describes the 250 S, so treat 650 mm as approximate).

**2. ALOHA 2.** ALOHA 2 Team (J. Aldaco, T. Armstrong, ..., C. Finn, ..., T. Z. Zhao). *ALOHA 2: An Enhanced Low-Cost Hardware for Bimanual Teleoperation.* arXiv:2405.02292 (2024). <https://arxiv.org/abs/2405.02292>
- "2 smaller WidowX arms (Trossen Robotics, b) (the \"leader\")" (after "two ViperX 6-DoF arms ... (the \"follower\")")
- "The follower joints are synchronized with the leader arms"
- "users teleoperate the follower arms by backdriving, or"
- Size: "smaller" only.

**3. AirExo.** Hongjie Fang, Hao-Shu Fang, Yiming Wang, Jieji Ren, Jingjing Chen, Ruo Zhang, Weiming Wang, Cewu Lu. *AirExo: Low-Cost Exoskeletons for Learning Whole-Arm Manipulation in the Wild.* arXiv:2309.14975 (2023). <https://arxiv.org/abs/2309.14975>
- "we dimension AirExo to be 80% of the robot's size"
- "After calibration with a dual-arm robot, AirExo can achieve precise joint-level teleoperations of the robot"
- "we can simply scale the exoskeleton range using coefficients" (the per-joint gain k_i; with k_i = 1 it is the plain 1:1 angle copy we use)
- Size: 80 % of the robot's size.

**4. GELLO.** Philipp Wu, Yide Shentu, Zhongke Yi, Xingyu Lin, Pieter Abbeel. *GELLO: A General, Low-Cost, and Intuitive Teleoperation Framework for Robot Manipulators.* arXiv:2309.13037 (v2 July 2024). <https://arxiv.org/abs/2309.13037>
- "We build GELLO as a small-scale version of the target arm which possesses a kinematically equivalent structure"
- "Joint positions are read from the GELLO device and directly sent as a joint command to the target arm"
- "while still allowing the user to operate full-scale robot arms"
- Size: not stated.

**5. FACTR.** Jason Jingzhou Liu, Yulong Li, Kenneth Shaw, Tony Tao, Ruslan Salakhutdinov, Deepak Pathak. *FACTR: Force-Attending Curriculum Training for Contact-Rich Policy Learning.* arXiv:2502.17432 (2025). <https://arxiv.org/abs/2502.17432>
- "scaled-down but kinematically equivalent version of the follower arms"
- "allowing intuitive control through joint space mapping, where the leader"  (the sentence continues "... joint positions are mirrored as targets for the follower")
- Size: not stated.

**6. PAPRLE.** Obin Kwon, Sankalp Yamsani, Noboru Myers, Sean Taylor, Jooyoung Hong, Kyungseo Park, Alex Alspach, Joohyung Kim. *PAPRLE (Plug-And-Play Robotic Limb Environment): A Modular Ecosystem for Robotic Limbs.* arXiv:2507.05555 (2025). <https://arxiv.org/abs/2507.05555>
- "The puppeteer device is a low-cost, 3D-printed, scaled-down version of the robot"
- "which are scaled replicas of different arms such as PAPRAS, UR5, and Unitree"
- "the follower directly tracks the commanded joint positions"
- Size: not stated.

**7. Sujit et al.** Shivakanth Sujit, Luca Nunziante, Dan Ogawa Lillrank, Rousslan Fernand Julien Dossa, Kai Arulkumaran. *Improving Low-Cost Teleoperation: Augmenting GELLO with Force.* IEEE/SICE International Symposium on System Integration (SII) 2025 (as stated in the arXiv comments; DOI 10.1109/SII59315.2025.10871050). arXiv:2507.13602. <https://arxiv.org/abs/2507.13602>
- "The GELLO leader robot is a kinematically-scaled version of the follower"
- "are a scaled version of the follower" (the Denavit-Hartenberg parameters; the linear part of the leader's Jacobian is scaled, the angular part is not)
- Why we care: with scaled links the joint ANGLES are the invariant, forces and Cartesian speeds are not. Ours is the same situation with a non-uniform scale.

**What the literature does and does not give us.** ALOHA (leader ~13 % shorter) and AirExo (80 %) give numbers; our ratio is larger (the
leader's reach is ~55 % of the follower's: 1/1.8). GELLO, FACTR and PAPRLE use scaled replicas without stating the ratio.
**The same arm family is not covered:** I found no verifiable example of an SO-100/SO-101 leader driving a different follower
(only same-model pairs in the LeRobot documentation and community repositories), so this pairing is new in the LeRobot community; the
evidence is by analogy plus our own simulation below.

**Dropped (could not be verified or do not say what we hoped).** Mobile ALOHA (Fu, Zhao, Finn, arXiv:2401.02117): opened, it reuses the ALOHA leaders
and does not itself say "smaller" or "joint-space", so ALOHA is cited instead. Global-Local Interface for On-Demand Teleoperation
(Zhou et al., arXiv:2502.09960): says scaled-replica masters are "a popular design" but gives no system or numbers. Classic kinematically
dissimilar master-slave work (e.g. exoskeleton-to-virtual-arm mapping): uses Cartesian/task-space mapping, not joint space, so it
does not support our case. An "SO-100/SO-101 leader with a different follower" search: nothing verifiable. Unverified snippets from aggregator sites (UR5 "link scaling 0.2-0.3x", "alpha = 0.65") were not used.

## 2. Our simulation demos

Setup: the IK chess simulator of issue #28 (branch `ik-chess`, PR #33, commit 7fee76c1, run on a `git archive` snapshot), arm models from
`src/robot/arms/make_arm.py` (`stock`, `ext:140,150`), a **57 mm board with a 25 mm border**, pan axis 100 mm from the playing area (`layout.recommended_gap(25)`),
robot on White's side so a8 and h8 are the far corners. The "operator" is scripted: the planner plans the move for the long follower and the joint targets it
produces are the angles the operator's hands put on the leader (a person who watches the follower's gripper reaches the same angles). Then those angles go through the whole
LeRobot chain and the follower only gets angles, with NO re-planning (`replay_leader.py`):

`leader angle -> 12-bit ticks -> degrees = (raw - (range_min+range_max)/2) * 360/4095 -> follower goal ticks = int(deg * 4095/360 + mid) -> follower joint angle -> soft limit -> physics`

(formulas from `lerobot/motors/motors_bus.py`, `MotorNormMode.DEGREES`, the default of both `so_leader` and `so_follower` in LeRobot 0.6.1; the leader's calibration is the real recorded stock calibration from `third_party/vla-chess/arm/so101_follower_calib.json`).

| run | e7e5 placement error | a8a6 (far corner) placement error |
|---|---|---|
| planner on the follower (reference) | 1.1 mm | 9.2 mm |
| angle copy, no quantisation | 1.1 mm | 9.2 mm |
| **angle copy through the LeRobot chain** (quantisation + int truncation) | **1.3 mm** | **9.7 mm** |

Both moves complete: pawn on e5 / rook on a6, nothing else displaced by more than 2 mm, the clock pressed. a8 is the far corner. (h8h5 did not plan: the planner's own run ended with "target h5 not occupied", before any teleop; a8a5 failed the same way; a8a6 is the corner move that plans.) a8a6 has the larger error because that is what the planner achieved on its own (9.2 mm; the 57 mm square tolerates it).

**Video:** `results/leader_stock/leader_stock_side_by_side.mp4` (1080p, GPU/EGL, MSAA 8, CRF 18, 25 fps): stock leader on the left holding the operator's angles, long follower on the right, joint angles printed
under both. Frames of it are slides 10-11 of the deck (`ffmpeg -ss 6.5 -i leader_stock_side_by_side.mp4 -frames:v 1 -vf scale=1600:-1 results/leader_stock/feh/10_video_e7e5.png`, `-ss 25` for slide 11, `-ss 4` on the real-data video for slide 12). I checked the video frame by frame at 3 s intervals: the leader is fully in view throughout, the follower's gripper reaches the a8 corner, the text is legible.

### Numbers (all from `results/leader_stock/*.json`)

- **Angles identical.** Commanded follower angle vs leader angle: at most 0.044 deg (half an encoder tick) on every joint. The follower's measured angle lags its command by at most 1.6 deg (0.6 deg 95th percentile), the usual SO-101 servo lag (slide 02).
- **TCP scale.** Same angles, the follower's tool-tip distance from the pan axis is **1.8 x** the leader's (median 1.8-1.9 over the two moves; 1.45-2.0 x across the 64 squares), not constant because the wrist and gripper are not lengthened.
  Leader reach 177-298 mm against follower 219-547 mm (slides 03, 04).
- **Per-joint mapping.** The leader's map of the board is a squashed, non-uniform copy: the best uniform scale fits the 64 squares only to 13 mm rms (28 mm max, half a square, in follower units); x-scale 2.2, depth scale 1.8. So the leader's hand never "looks like" the board: operators steer by the follower (slide 04).
- **Joint ranges.** The 64 vertical grasps need pan +-57 deg, lift -42..+74 deg, elbow -81..+68 deg, wrist flex 53-95 deg: all inside the joint limits both arms share.
- **Soft limit (shoulder_lift >= -55 deg since #151; hard stop -60 deg; it was -58).** In our moves the deepest lift is -28.6 deg (28 deg of margin) and a vertical grasp on any square needs -42 deg (pawn) / -48 deg (king) at most: no clipping. **Real stock-arm teleop** (Kripner's 261 king episodes, 61 547 frames): **2.2 % of frames and 18 % of episodes** have the leader's shoulder_lift below -57 deg (deepest -74 deg; slide 06). The follower then holds at its stop (the servo's position limit, written from the recorded `range_min`) and that joint stops following; it follows again when the leader comes back past the limit.
  The IK sim uses -57 deg (`LIFT_LIMIT_LONG`); `src/robot/arms/VERIFICATION.md` (spring section) specifies a software limit of -58 deg with the hard stop at -60 deg: use -55 (#151: the steel-pin anchor stack) in the real follower.
- **Encoder resolution.** One 12-bit tick (0.088 deg) of the leader moves the follower's tool tip by 0.2-0.86 mm (worst joint pan/lift, 0.43 mm for the stock arm); a 57 mm square is 66+ ticks. Follower backlash (+-0.5 deg) is the larger term: up to 4.9 mm at the long tool tip, and it does not depend on the leader (slide 05).
- **Leader handling effort, no spring.** Gravity torques at the operator poses (model, stock masses): lift 0.7 N m, elbow 0.36 N m, wrist 0.1 N m, i.e. about **3 N at the handle** to hold the pose (2.7 N median). A hypothetical long leader would be 3.6 N: weight was never the problem, the structure was (10-14 N capacity). The model's gripper stands in for the leader's handle: weigh the real leader to confirm (slide 07). ALOHA reports the heavier leader helps (it "prevents the user from moving too fast"), so ~3 N of static load is not a defect.
- **Check the leader's clearance to its desk.** At the near squares the same angles put the follower-gripper model's tool-centre point on the STOCK arm up to 16 mm below the plane of the leader's base (-19 mm over the operator's poses); the wrist and gripper bodies stay at least 79 mm above it. The real leader has a trigger handle, not the follower's jaws, and I did not model it, so this is a flag, not a finding: when you first sit at the leader, check that its handle clears the desk at the near-square poses (rank 1-2) and, if not, clamp it at the table's edge so it can dip below the surface (slide 04).

### Real-data replay (stock leader to stock follower, then the same angles on the long arm)

Kripner's `Kripi/so101-chess-king-moves-real` (261 real teleop episodes, 30 fps; `action` is the stock LEADER's reading, `observation.state` the stock follower's; only these parquet columns were read, no video).
`real_data.py` converts the leader angles with his calibration (`arm/mapping.py`) and runs both arms' kinematics:

- Check on the stock arm: at the grasp and at the release the stock TCP is within one cell (median 24 mm, 90th percentile 33 mm, cell 31 mm) of the move's source/target cell on his board, so the angle-to-pose chain is right.
- Same angles on the long arm: tool-tip distance from the pan axis **median x1.57** (stock 110-300 mm, long 123-543 mm at p5-p95), tool-tip height 152-478 mm instead of 49-239 mm; no frame goes through the table (slide 08).
- **Video:** `results/leader_stock/real_replay_stock_vs_long.mp4` (1080p, kinematic replay, no physics): episode 1 (king a3 to g1) of the recording drives a stock arm (what was recorded) and the long arm (the same angles) over his board: the long arm's reach is 1.6-1.9 x and it passes well beyond the 31 mm board. Slide 12 is a frame of it.
- What changes: where the tool tip goes, not the angles. The 31 mm board of the recording would be 57 mm on the long arm and the operator re-aims by watching the follower. (A true open-loop replay of these 261 episodes would miss every grasp, as expected: they were recorded for a different board and arm.)

## 3. Operator guidance

1. **Watch the follower's gripper, not your hand.** The leader's hand moves about half as far as the follower's tool tip (1.5-2.0 x, varying with pose) and its path is a squashed copy of the board (slide 04).
2. **Soft limit.** Do not pull the leader's shoulder back past -57 deg; nothing on the board needs it. If the follower stops following in lift, bring the leader's shoulder forward until it does (the follower is held by its servo position limit, or by the clip in the teleop script, above the post at -60 deg).
3. **Calibrate so the two arms agree on the midpoint, without moving the follower's stop (the one real hazard).** LeRobot's degree normalisation subtracts the MIDPOINT of the recorded range, and `write_calibration` writes the same `range_min`/`range_max` into the servo's `Min_Position_Limit`/`Max_Position_Limit` registers (`lerobot/motors/feetech/feetech.py`). Two consequences for the long follower, whose shoulder_lift range is cut by the spring post at about -57/-60 deg:
   - Its recorded `range_min` must stay at the post: it is the hardware stop that keeps the servo off the post. (Stock LeRobot has no software clip; our `soft_limit` in the sim stands for this register plus a clip in the teleop script.)
   - But the cut range moves its midpoint by 261 ticks (23 deg at a -57 deg stop, 21 deg at the -60 deg hard stop) relative to the leader's, and EVERY lift command is then that far off: the replay misses the pick (placement error 48 mm, a neighbouring pawn knocked, slide 09).
   - Do NOT fix it by lowering the follower's `range_min`: that also moves the stop past the post. The fix is in code: [`teleop_long.py`](../src/robot/arms/leader_stock/teleop_long.py) (below) keeps both calibrations as recorded, adds the constant `(mid_leader - mid_follower) * 360/4095` degrees to every joint's command, clips shoulder_lift to [-58, +100] deg and the other joints to the follower's calibrated range, and logs every clip. Stock `lerobot-teleoperate` does none of this, so use `teleop_long.py` instead of it.
   - Verify with `teleop_long.py --check-only` (below): arms hand-posed in the same physical pose (READY), the follower's reading minus the wrapper's command must be within a few tenths of a degree on every joint; sweep the other joints to their mechanical stops on both arms so their midpoints agree within a few ticks.
   - Keep `use_degrees=True` on both arms (the LeRobot 0.6.1 default): in range mode each arm's recorded range maps to +-100, so the cut lift range would also change the GAIN of the copy, not only its offset.
   How much midpoint error is tolerable is not a fixed number. Open-loop replay (no human, no vision, slide 09; gripper excluded from the shift, since LeRobot normalises it differently) of e7e5 still places the pawn (1-10 mm) with up to 8 ticks (0.7 deg) of midpoint error on every arm joint, and misses the pick at 12 ticks (1.05 deg; the pawn never leaves e7). The a8a6 corner grasp fails already at 1 tick: it is marginal even with perfect calibration (the planner alone places 9 mm off; ±1 tick flips whether the jaw catches the rook), so that curve is contact chaos, not a calibration tolerance. A person corrects while watching the follower, and Kripner's real stock pairs differ by 0.8-2.4 deg on average (leader action vs follower state) and still work. Aim for a few ticks, not 23 degrees.
4. Keep the leader's calibration file under the same id between sessions; do not recalibrate the leader without recalibrating (and re-matching) the follower.
5. Do not run teleop for the first time with the gripper near pieces: start from READY, move one joint at a time, compare the two arms' joint readings on the screen (LeRobot's teleoperate data display), then play.
   (Agents never command the real arm; this is for the person at the robot.)

## Teleop and calibration steps (for the person at the robot)

**Agents never run any of this against the real arm.** The tool is tested only on a mocked bus (`tests/test_teleop_long.py`, `mock_bus.py`) and in simulation.
**One approved exception (Andrew, 2026-12-14, #535):** the browser or gamepad game in `ik_chess/teleop_game/live/` drives the real long arm through `robot_teleop.py`, with its own safety chain (see its README). Andrew: "this is fine. make sure you can also connect a ps4/xbox controller to the computer to control it." Everything else uses `teleop_long.py`.
`src/robot/arms/leader_stock/teleop_long.py` wraps a stock `so_leader` driving the long `so_follower`:

| what it does | how |
|---|---|
| per-joint offset | `follower_deg = leader_deg + (mid_leader - mid_follower) * 360/4095 (+ --trim)`; `mid = (range_min + range_max)/2` read from the two calibration JSONs |
| shoulder_lift limit | clipped to [-55, +100] deg in the model frame (0 = the middle pose both arms were homed in; the post is at -60 deg); in follower degrees the clip is `(2048 + deg*4096/360 - mid_follower) * 360/4095` |
| other joints | clipped to the follower's calibrated `[range_min, range_max]`; gripper to 0-100 |
| clip log | every frame that clips goes to a JSONL file (`--clip-log`, default `teleop_long_clips.jsonl`: time, joint, requested, sent, reason); a console line when a joint starts and stops clipping; a summary at exit |
| calibration | never touched: `connect(calibrate=False)` on both arms, so the follower's `range_min` stays at the post (the servo's own position limit is a second barrier behind the clip) |
| `--dry-run` | connects only the leader, prints the follower commands, and does NOT connect the follower or send anything |
| `--check-only` | read-only start check (see step 4) |
| live safety | needs `--i-am-at-the-robot`; refuses to start if the follower is more than 20 deg from the first command; LeRobot's `max_relative_target` is set to 8 deg per tick by default; refuses if either arm's servo registers do not match its calibration file |

**Steps (once per arm, then per session).**
0. **Ids.** The long follower's LeRobot id is **`so101_long_follower`** (calibration `calib/lerobot/robots/so_follower/so101_long_follower.json`); the stock leader's is `leader`. The wrappers default to these; any follower id containing "long" counts as long, and both wrappers refuse an id without "long". Use the id consistently: the shell guard, `record_demos.py` and the wrappers all key on it.
1. **Calibrate the leader** as in the LeRobot SO-101 guide (`lerobot-calibrate --teleop.type=so101_leader --teleop.port=<port> --teleop.id=leader`): middle pose, then sweep every joint through its full range. Nothing is special about the stock leader.
2. **Calibrate the long follower the same way** (`lerobot-calibrate --robot.type=so101_follower --robot.port=<port> --robot.id=so101_long_follower`; calibration is not teleoperation, so this stock command is fine), with ONE difference in how you sweep: move shoulder_lift down only until it touches the spring post and no further (never force it); the recorded `range_min` is then the post, which is exactly what we want the servo's position limit to be. Do NOT edit the JSON afterwards (and never lower `range_min`). The calibration files are in `$HF_LEROBOT_CALIBRATION/teleoperators/so_leader/<id>.json` and `.../robots/so_follower/<id>.json`.
3. **Dry run, leader only** (nothing can move): `python src/robot/arms/leader_stock/teleop_long.py --leader-port <p> --leader-id leader --follower-id so101_long_follower --dry-run` (both ids are the defaults, so `--leader-port <p> --dry-run` is enough).
   The first lines print the offsets: expect shoulder_lift about -21 deg (the post cut the follower's range) and every other joint within about +-3 deg (a few ticks). A larger offset on another joint means one of the two sweeps missed a stop: recalibrate that arm. Move the leader by hand and watch the commands; push shoulder_lift back past -58 deg and see the `[clip]` line.
4. **Read-only start check.** With both arms hand-posed in the SAME physical pose (READY; the follower is only held, nothing is sent) run the same command with `--check-only --i-am-at-the-robot --follower-port <p>`. It prints follower minus command per joint and suggests `--trim` values for anything off by 0.3 deg or more. Add those to the live command. Anything above about 2 deg means a bad calibration: stop and redo it.
5. **Live** (person at the robot, hand on the leader, E-stop in reach, workspace clear): same command with `--i-am-at-the-robot --follower-port <p> [--trim ...]`. Start from READY, move one joint at a time first, then do a move without pieces, then play. Watch the follower's gripper, not your hand. Stop with Ctrl-C.
6. **After the session** read the summary and the clip log: lift clips mean the leader's shoulder went back past -55 deg (bring it forward); clips on other joints mean a calibration range is narrower than the other arm's.

**Tested without hardware.** `tests/test_teleop_long.py` (20 tests, mocked Feetech bus that applies LeRobot's DEGREES normalisation, int() truncation and the servo position limits): the long follower calibrated naively (post at -60 deg) is 21.4 deg off in lift through the stock chain, within 0.2 deg of the leader through the wrapper; the -58 deg clip and its log; the other joints' clips; `range_min` never written; `--dry-run` never touching the follower; live mode refusing to start when the arms disagree; the `--check-only` trim; and the CLI on fake `lerobot` modules.
**Calibration-hazard replay in the physics sim** (the e7e5 operator trajectory, mocked-bus chain with the follower recorded to the -60 deg post; `replay_leader.py` variants `post60_naive` and `post60_teleop_long`): through the stock chain the pick is missed on e7e5 (the pawn never leaves e7: placement error 110 mm) and a8a6 ends 62 mm off with two neighbouring pieces displaced; through `teleop_long.py` the same follower placement is **1.28 mm on e7e5 and 9.70 mm on a8a6**, i.e. back to the planner's own 1.1 / 9.2 mm and the 1.3 / 9.7 mm of the ideal chain, with no clip events. (The 48 mm figure above is the same hazard with the post at -57 deg and a simple shift model; with the -60 deg hard stop the shift is 21 deg and the miss larger.) Results: `results/leader_stock/replay_*_post60_*.json`.

### Recording demonstrations with the long arm (`record_long.py`)

`src/robot/arms/leader_stock/record_long.py` is the recording counterpart: the same offset and clips, the same three stages (`--dry-run`: leader only, nothing sent or recorded; `--check-only`: read-only start check; live with `--i-am-at-the-robot`), and it writes a LeRobot v3 dataset the way `lerobot-record` does, with two differences that matter:
- the stored `action` is the CORRECTED command that was actually sent to the follower (offset, clips, then LeRobot's `max_relative_target`), not the raw leader reading that stock `lerobot-record` stores (that raw reading would replay ~21 deg off on the long arm); `observation.state` and the camera frames are recorded as usual;
- the clip events of each episode go to `<dataset>/meta/teleop_long.json` (first 200 events with frame index, clip-frame counts per joint, the offsets, trims and limits used).

```bash
python src/robot/arms/leader_stock/record_long.py --leader-port /dev/ttyACM1 --follower-port /dev/ttyACM0 --dataset-repo-id local/my_king_moves \
    --task "Move the king from e2 to b3" --overhead 0 --wrist 2 --num-episodes 1 --episode-time-s 20 [--resume] --dry-run | --check-only --i-am-at-the-robot | --i-am-at-the-robot
```
`src/policy/record_demos.py` (one king move per episode, grading) does this for you: with the default `--follower-id so101_long_follower` it calls `record_long.py` per episode and needs one of `--dry-run`, `--check-only`, `--i-am-at-the-robot` (without a stage flag it refuses and says why); with a stock follower id it still uses `lerobot-record`. Ctrl-C discards the episode in progress. Tested on the mocked bus and on the real `LeRobotDataset` (`tests/test_record_long.py`, `tests/test_record_long_lerobot.py`).

### Why you cannot pick the wrong script (layers)

1. `AGENTS.md`: a hard rule for agents (never recommend or run `lerobot-teleoperate`, `lerobot-record`, or the stock path of `record_demos.py` with the long arm; point to this page).
2. **Shell guard** `setup/long_arm_guard.sh`, sourced by `setup/env.sh` (bash and zsh): `lerobot-teleoperate` and `lerobot-record` are shell functions that refuse (exit status 2) when `--robot.id` contains "long" (`--robot.id=x` or `--robot.id x`), printing the exact `teleop_long.py` / `record_long.py` commands with your ports and ids filled in; any other id passes straight through (`command lerobot-teleoperate "$@"`). It is an interactive-shell convenience: `command lerobot-teleoperate` bypasses it and non-interactive shells do not source `env.sh`, which is why the other layers exist (`tests/test_shell_guard.py`).
3. `src/policy/record_demos.py` routes the long arm through `record_long.py` or refuses.
4. The wrappers themselves refuse a follower id without "long", never calibrate, never write `range_min`, and need `--i-am-at-the-robot` for anything that can move the arm.
5. The vendored `so101e` plugin's examples (an extended LEADER) do not apply: see `hardware/so101_long_print/upstream/rabhishek100/NOTE_STOCK_LEADER.md`.

## 4. Build impact

- **No leader printing, no leader spring, no leader anchoring changes.** The leader is the stock SO-101 leader, assembled as in the LeRobot SO-101 guide, clamped as stock (see the overhang note above). The print kit therefore has only follower parts.
- The follower keeps its spring and post (VERIFICATION.md); the software lift limit lives in the follower's configuration.
- Nothing in `hardware/`, `STRUCTURAL_VERIFICATION.md` or `ANTI_TIP.md` is edited here; the other agents update those.

## Reproduce

```bash
export IK_CHESS_ROOT=<ik-chess checkout or snapshot>   # git archive 7fee76c1 ik_chess src | tar -x -C DIR
PY=<python with mujoco, lerobot deps>; D=src/robot/arms/leader_stock
MUJOCO_GL=osmesa $PY $D/plan_operator.py e7e5 a8a6          # step 1: the scripted operator's joint angles (dibs, 1.5 GB)
MUJOCO_GL=osmesa $PY $D/replay_leader.py e7e5 a8a6 --frames # step 2: the LeRobot chain + physics replay, calibration variants
$PY $D/analysis_ops.py e7e5 a8a6; $PY $D/analysis_board.py; $PY $D/real_data.py
$PY $D/plots.py                                             # figures + the deck in results/leader_stock/feh/
MUJOCO_GL=egl $PY $D/render_video.py results/leader_stock/leader_stock_side_by_side.mp4 e7e5 a8a6   # dibs --vram 1G
```
Heavy jobs go through `dibs`. View the deck: `cd results/leader_stock/feh && feh --caption-path captions --draw-filename --scale-down --auto-zoom --image-bg black -g 2300x1450 [0-9]*.png`.
