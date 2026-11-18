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
Authors were checked on the arXiv abstract pages for ALOHA 2, AirExo and GELLO. Venue is given only where I could confirm it; the rest are cited as arXiv preprints.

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
Robotics: Science and Systems (RSS) 2023. arXiv:2304.13705. <https://arxiv.org/abs/2304.13705>
- "we use direct joint-space mapping from a smaller robot, WidowX"
- "whose joints are synchronized with the larger ViperX"
- "Joint space mapping, on the other hand, guarantees high-bandwidth control within the joint limits"
- "The weight of the leader robot prevents the user from moving too fast" (relevant to the hand-effort point below)
- Size: the paper's Fig. 3 lists the ViperX follower as "Reach 750mm Span 1500mm". It gives no WidowX numbers; the leader's reach of 650 mm
  is from the vendor's WidowX 250 page <https://www.trossenrobotics.com/widowx-250> (that page describes the 250 S, so treat 650 mm as approximate).

**2. ALOHA 2.** ALOHA 2 Team (J. Aldaco, T. Armstrong, ..., C. Finn, ..., T. Z. Zhao). *ALOHA 2: An Enhanced Low-Cost Hardware for Bimanual Teleoperation.* arXiv:2405.02292 (2024). <https://arxiv.org/abs/2405.02292>
- "2 smaller WidowX arms"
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

**5. FACTR.** Jason Jingzhou Liu et al. (Liu, Li, Shaw, Tao, Salakhutdinov, Pathak). *FACTR: Force-Attending Curriculum Training for Contact-Rich Policy Learning.* arXiv:2502.17432 (2025). <https://arxiv.org/abs/2502.17432>
- "scaled-down but kinematically equivalent version of the follower arms"
- "allowing intuitive control through joint space mapping, where the leader"  (the sentence continues "... joint positions are mirrored as targets for the follower")
- Size: not stated.

**6. PAPRLE.** Kwon et al. *PAPRLE (Plug-And-Play Robotic Limb Environment).* arXiv:2507.05555 (2025). <https://arxiv.org/abs/2507.05555>
- "The puppeteer device is a low-cost, 3D-printed, scaled-down version of the robot"
- "which are scaled replicas of different arms such as PAPRAS, UR5, and Unitree"
- "the follower directly tracks the commanded joint positions"
- Size: not stated.

**7. Sujit et al.** Sujit, Nunziante, Lillrank, Dossa, Arulkumaran. *Improving Low-Cost Teleoperation: Augmenting GELLO with Force.* arXiv:2507.13602 (2025). <https://arxiv.org/abs/2507.13602>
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
under both. Stills are slides 10-11 of the deck.

### Numbers (all from `results/leader_stock/*.json`)

- **Angles identical.** Commanded follower angle vs leader angle: at most 0.044 deg (half an encoder tick) on every joint. The follower's measured angle lags its command by at most 1.6 deg (0.6 deg 95th percentile), the usual SO-101 servo lag (slide 02).
- **TCP scale.** Same angles, the follower's tool-tip distance from the pan axis is **1.8 x** the leader's (median 1.8-1.9 over the two moves; 1.45-2.0 x across the 64 squares), not constant because the wrist and gripper are not lengthened.
  Leader reach 177-298 mm against follower 219-547 mm (slides 03, 04).
- **Per-joint mapping.** The leader's map of the board is a squashed, non-uniform copy: the best uniform scale fits the 64 squares only to 13 mm rms (28 mm max, half a square, in follower units); x-scale 2.2, depth scale 1.8. So the leader's hand never "looks like" the board: operators steer by the follower (slide 04).
- **Joint ranges.** The 64 vertical grasps need pan +-57 deg, lift -42..+74 deg, elbow -81..+68 deg, wrist flex 53-95 deg: all inside the joint limits both arms share.
- **Soft limit (shoulder_lift >= -57/-58 deg; hard stop -60 deg).** In our moves the deepest lift is -28.6 deg (28 deg of margin) and a vertical grasp on any square needs -42 deg (pawn) / -48 deg (king) at most: no clipping. **Real stock-arm teleop** (Kripner's 261 king episodes, 61 547 frames): **2.2 % of frames and 18 % of episodes** have the leader's shoulder_lift below -57 deg (deepest -74 deg; slide 06). The follower then holds at the limit and the gripper stops following in that joint; it follows again when the leader comes back past the limit.
  The IK sim uses -57 deg (`LIFT_LIMIT_LONG`); `src/robot/arms/VERIFICATION.md` (spring section) specifies a software limit of -58 deg with the hard stop at -60 deg: use -58 in the real follower.
- **Encoder resolution.** One 12-bit tick (0.088 deg) of the leader moves the follower's tool tip by 0.2-0.86 mm (worst joint pan/lift, 0.43 mm for the stock arm); a 57 mm square is 66+ ticks. Follower backlash (+-0.5 deg) is the larger term: up to 4.9 mm at the long tool tip, and it does not depend on the leader (slide 05).
- **Leader handling effort, no spring.** Gravity torques at the operator poses (model, stock masses): lift 0.7 N m, elbow 0.36 N m, wrist 0.1 N m, i.e. about **3 N at the handle** to hold the pose (2.7 N median). A hypothetical long leader would be 3.6 N: weight was never the problem, the structure was (10-14 N capacity). The model's gripper stands in for the leader's handle: weigh the real leader to confirm (slide 07). ALOHA reports the heavier leader helps (it "prevents the user from moving too fast"), so ~3 N of static load is not a defect.
- **The leader's tool tip goes below its own base plane.** At near squares the same angles put the stock leader's TCP up to **16 mm below the plane of its base** (slide 04 note; operator poses: -19 mm). Clamp the leader at the edge of the table (overhang it) so its gripper can dip, or raise nothing: do not clamp it flat in the middle of a desk.

### Real-data replay (stock leader to stock follower, then the same angles on the long arm)

Kripner's `Kripi/so101-chess-king-moves-real` (261 real teleop episodes, 30 fps; `action` is the stock LEADER's reading, `observation.state` the stock follower's; only these parquet columns were read, no video).
`real_data.py` converts the leader angles with his calibration (`arm/mapping.py`) and runs both arms' kinematics:

- Check on the stock arm: at the grasp and at the release the stock TCP is within one cell (median 24 mm, 90th percentile 33 mm, cell 31 mm) of the move's source/target cell on his board, so the angle-to-pose chain is right.
- Same angles on the long arm: tool-tip distance from the pan axis **median x1.57** (stock 110-300 mm, long 123-543 mm at p5-p95), tool-tip height 152-478 mm instead of 49-239 mm; no frame goes through the table (slide 08).
- What changes: where the tool tip goes, not the angles. The 31 mm board of the recording would be 57 mm on the long arm and the operator re-aims by watching the follower. (A true open-loop replay of these 261 episodes would miss every grasp, as expected: they were recorded for a different board and arm.)

## 3. Operator guidance

1. **Watch the follower's gripper, not your hand.** The leader's hand moves about half as far as the follower's tool tip (1.5-2.0 x, varying with pose) and its path is a squashed copy of the board (slide 04).
2. **Soft limit.** Do not pull the leader's shoulder back past -57 deg; nothing on the board needs it. If the follower stops following in lift, bring the leader's shoulder forward until it does; nothing is damaged (the clip is in software, the post is at -60 deg).
3. **Calibrate with matched range midpoints (the one real hazard).** LeRobot's degree normalisation subtracts the MIDPOINT of the recorded range. The long follower's shoulder_lift range is cut by the spring post at about -57/-60 deg, so a naive calibration moves its midpoint by 261 ticks (23 deg; 21 deg at the hard stop) and EVERY lift command is that far off:
   the replay misses the pick (placement error 48 mm, a neighbouring pawn knocked). A small mismatch is already visible open-loop: e7e5 tolerates about 0.7 deg of midpoint error on every joint, the far a8a6 move fails at 0.18 deg (slide 09; open-loop replay is stricter than a person who corrects while watching, but a 0.2 deg offset is still 2 ticks, so check it).
   After calibrating, compare the same physical pose on both arms (e.g. the READY pose, lift -39 deg) and edit `range_min` of the follower's lift in its calibration JSON so that its midpoint equals the leader's (`mid = (range_min + range_max) / 2`); check that the reading at READY agrees to within 1-2 ticks. Keep `use_degrees=True` on both arms (the LeRobot 0.6.1 default): the range mode maps each arm's recorded range to +-100, so the cut lift range of the long follower would also change the GAIN of the copy, not only its offset.
4. Keep the leader's calibration file under the same id between sessions; do not recalibrate the leader without recalibrating (and re-matching) the follower.
5. Do not run teleop for the first time with the gripper near pieces: start from READY, move one joint at a time, compare the two arms' joint readings on the screen (LeRobot's teleoperate data display), then play.
   (Agents never command the real arm; this is for the person at the robot.)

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
