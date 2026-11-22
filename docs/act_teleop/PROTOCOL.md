# ACT grasp demos: teleop data collection protocol (v2)

Goal: teleoperated demos of one skill, **"from the hover above a square, grasp the piece and lift it"**, used to train
one grasp policy (ACT, or SmolVLA, from the same dataset) for every piece type. IK (Andrew) gets the gripper to the
hover, carries the piece and places it. The learned policy only does the grasp.

The episode-by-episode plan is in [episode_schedule.csv](episode_schedule.csv): round 1 = episodes 1 to 120,
round 2 = 121 to 240, in recording order, with a `done` column to tick. The 30 test tries are in
[eval_schedule.csv](eval_schedule.csv). The code for checking the data, training and testing is in
[src/policy/act_grasp/](../../src/policy/act_grasp/README.md).

## 0. Before you record anything (updated after 2026-11-21)

**IK goes first.** On 2026-11-21 IK alone picked up the queen and placed it, with the cameras finding the piece to within
1 to 4 mm (branch `nov21`, `docs/NOV21.md`). So run the IK pick on every piece type first, about 10 tries each, centred
and off-centre. **Record ACT demos only for the piece types IK keeps failing** (the knight is the likeliest), or for
the full set if the IK-only vs IK + ACT comparison is part of the write-up.

**The rig is Jack's of 2026-11-21**, not the one older docs assume. Take every value from `calib/ik_real.json` on
`nov21`:

| | Value |
|---|---|
| Follower | stock SO-101, LeRobot id **`New`**, port `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B91027328-if00` |
| Wrist camera | `/dev/v4l/by-id/usb-Global_Shutter_Camera_Global_Shutter_Camera_01.00.00-video-index0` |
| Overhead camera | `/dev/v4l/by-id/usb-046d_HD_Pro_Webcam_C920_438E8F5F-video-index0` |
| Board | 27.25 mm squares, 2.1 mm hinge gap between ranks 4 and 5, rank 8 nearest the arm |
| Pieces (height) | king 53, queen 50, knight 40, bishop 36, rook 33, pawn 28 mm |

**Four rules from that day that apply to demos too:**
1. **Connect only with the arm at rest.** `lerobot-record` and `lerobot-teleoperate` run LeRobot's connect, which turns
   torque OFF on every servo first. An arm holding a pose falls (it did). Start them with the follower resting on its
   stops, never right after an IK run left it holding somewhere.
2. **Move the leader slowly.** Teleop has no speed limit. The follower's wrist overloads at about 90 deg/s under load,
   and the servo then switches its torque off.
3. **Don't squeeze.** The gripper is position controlled: closing the leader past the piece makes the follower squeeze
   harder and harder (the queen shot out of the jaws). Close the leader until the jaws touch the piece, then stop.
4. **Grip below the head.** Pads on the queen's rounded crown slipped and it fell. Grip around these heights above the
   board (`nov21-int`'s measured grasp heights): pawn 17.5, knight 17.5, bishop 22.5, rook 20, queen 27.5,
   king 37.5 mm.

**Use the rig's calibration file.** `lerobot-record` reads the follower's calibration from `calib/lerobot/` of the
checkout you run it in (`source setup/env.sh`). `New.json` is only on `nov21`, so record from a `nov21` checkout, or
copy `calib/lerobot/robots/so_follower/New.json` into the same path here. Without it LeRobot starts a new calibration.

**Lock the cameras' settings before recording.** Autofocus off, manual exposure and white balance, the same values the
IK runner uses (`calib/camera_color.json` on `nov21`). The C920 forgets its manual exposure value every time it is
opened, so set it again (with `v4l2-ctl`, as `scripts/nov21/grab.py` does) before each recording run, and check that
the first frames of each block look the same.

## 1. What one episode is

```
 reset (not recorded)                 | episode (recorded)                                      | reset (not recorded)
 operator drives the arm to the hover | descend, centre on piece, close, lift ~5 cm, hold 1 s   | set the piece down,
 over the next square, gripper open   |                                                         | setter re-places it
```

| | Definition |
|---|---|
| **Start** | The gripper is **above the centre of the square** (not above the piece), open to the same width every time, jaws pointing straight down, jaws closing toward/away from the arm, jaw tips at height **H** above the board. The piece sits under it, centred or off-centre as the CSV says |
| **How you get to the start** | **Teleoperate** there during the reset time (not recorded). See section 2 for why not IK |
| **Motion** | Descend to the piece's grip height (section 0), shift sideways to centre on the piece as you go, close **until the jaws touch, no further**, lift straight up. Slow and smooth. Same strategy every episode |
| **End** | Piece about 5 cm above the board, held still for about 1 s. Then press **Right arrow**. **No placing**: the episode ends with the piece in the air |
| **After the end** | During the reset: lower the piece and open (or the setter takes it out of the gripper), the setter places it as the next CSV row says, the operator drives to the next hover |
| **Length** | Usually 8 to 15 s. Cap: 20 s |
| **Keep** | Successful grasps only. Piece lifted, not dropped, no neighbour knocked over. Anything else: **Left arrow** (re-record) |

**Start height H.** H = 92 mm above the board, the IK runner's default hover, so demos start where IK will leave the
arm. The tallest piece on this rig is the 53 mm king, so 92 mm clears everything. Make a gauge: a strip of cardboard stood next to the square with a line at H. Bring the jaw tips level with it.

**The start varies on purpose, but only a little.** By eye you'll land a few mm off the square's centre and a little
above or below H. Leave it: IK also lands within about 5 mm, so this teaches the policy to start from where IK leaves
it. Don't start more than about half a square off, and don't spend time making it perfect.

## 2. Why teleop to the start, why no placing

**Teleop, not IK, to reach the start.** At test time IK hovers and then hands off to the policy, so starting the demos
from an IK hover would match best. But with `lerobot-record` the follower copies the leader from the first frame. If IK
moved the follower first, it would jump to wherever the leader is the moment teleop starts. Avoiding that needs a
handoff tool (IK moves, the operator matches the leader to the follower within a tolerance, then recording starts),
which doesn't exist yet. It also needs Andrew's IK, which isn't ready yet. Teleoperating to the hover during the reset
gives the same kind of start (gripper open, at H, roughly centred) with natural spread, and it works today.

**Check it later:** run the IK `hover-test` over the six training squares with `--record`, convert its joint log to
LeRobot units with `src/policy/act_grasp/ik_hover_to_lerobot.py` (the runner logs model angles with its joint offsets
applied, the demos store raw LeRobot readings), and compare with
`check_dataset.py local/act_grasp_v1 --ik-hover ik_hover.csv`. If the IK hover sits inside the spread of your demo
starts, you're fine. If it sits outside (for example, IK always hovers 2 cm higher), redo a few demos at the IK pose or
change H.

**No placing in the same episode.** In the real pipeline, IK carries the piece to another square and places it. Picking
up and setting down on the **same** square would teach the policy a behaviour it never uses, and it would mix two
skills that look different to the wrist camera (a piece below the gripper vs a piece in the gripper over an empty
square). Placing needs less precision too, since a piece held in the gripper is already centred under it. So: **IK
places**. If IK placement turns out sloppy, train a separate place skill (start: holding the piece at H over the target;
end: piece released, gripper lifted).

**How the policy stops at test time.** ACT has no "done" signal. The test code decides: once the jaw has closed on
something (jaw angle stops short of fully closed) and the gripper has risen about 4 cm (from forward kinematics),
control goes back to IK. The 1 s hold at the end of every demo makes sure the policy has learned to stay still there.

## 3. What varies, and how much

| Factor | Values | Why |
|---|---|---|
| Piece type | pawn, rook, bishop, queen, king, knight: **20 each per round** | Each type looks and grasps differently |
| Colour | white, black: 10 each per piece | The wrist camera sees them very differently |
| Offset inside the square | centre, or about 5 mm (1/5 of a 27.25 mm square) toward the arm, away, left, right | Matches IK error. Teaches it to centre |
| Neighbours | pieces (pawns are fine) on the left and right squares, or none | Fingers must not hit pieces next to it |
| Square | 6 training squares: **b7, g7** (near), **d4, e5** (middle), **b2, g2** (far) | Covers the reach and the base rotation. Corners and centre, so the test squares fall in between |
| Knight facing | toward the arm, away, left, right | The grasp changes with direction |

**Held-out squares, never recorded:** e7, c5, f3. Use them only for testing (section 7).

**How the 20 per piece are built:** 5 offsets × 2 colours × 2 neighbour settings = 20, so within each piece type every
combination of those three appears exactly once. Squares are spread so every piece meets every square 3 or 4 times.
Every pair of factor values appears at least 3 times in round 1 and at least 6 times after round 2. That's what
matters (section 8). The full set of combinations (6 × 2 × 6 × 5 × 2 = 720) isn't needed.

Orientation reminder: the robot plays black, so **rank 8 is nearest the arm** and rank 1 is farthest. If Andrew's hover
test shows a listed square is out of reach, swap in the nearest reachable square and note it in the CSV.

## 4. How many, in what order

| | Episodes | When |
|---|---|---|
| Pilot | 5 (throwaway dataset) | First, about 10 min |
| **Round 1** | **120** (episodes 1 to 120) | Today. About 75 to 90 min of recording |
| Round 2 | 120 more (121 to 240), same design | After testing the round 1 model, **if** it misses. Section 7 says how to decide |

Round 2 may change: if one piece type or offset fails much more than the rest, swap some round-2 rows for more of that
case instead of recording the same mix again.

## 5. Before recording (one-time)

1. **Follower calibration happens once, before demo 1, and never again.** The dataset stores joint angles in that
   calibration's units. If anyone re-runs `lerobot-calibrate` on the follower afterwards, the demos and the arm stop
   agreeing. Andrew's IK uses the same calibration, so agree on it together. Calibrate the leader too.
2. **Mount the cameras for good.** Overhead and wrist, focus fixed (autofocus off), cables taped. Don't touch them
   afterwards.
3. **Tape the board down.**
4. **Light:** the room light you'll test in. No moving shadows, no window behind the board.
5. **Measure your pieces** and fill in section 9.

## 6. Recording

**Roles (3 people)**

| Role | Does |
|---|---|
| Operator | Drives the leader arm, including to the hover during resets. Switch operators between blocks, not mid-block |
| Setter | Reads the next CSV row, places the piece (square, offset, knight facing, neighbours), ticks `done` |
| Keyboard / safety | Right = keep, Left = re-record. Watches the follower, hand near the power switch |

> **Which follower is it?** The command below is for a **stock** SO-101 follower (LeRobot id `follower`). If the
> follower is the **long arm** (id contains `long`, e.g. `so101_long_follower`), **never use `lerobot-record`**: its
> shoulder ends up about 21° off (repo rule in `AGENTS.md`). Use `src/robot/arms/leader_stock/record_long.py` instead,
> in its three stages (`--dry-run`, then `--check-only`, then `--i-am-at-the-robot`), with the same task string, camera
> indices, episode time and `--resume`. Details are in `docs/LEADER_STOCK.md`. The README says the long arm hasn't been
> built yet, so today it's most likely stock.

Record into one dataset in blocks of 10 (one piece type and one colour, as the CSV is ordered). Each block is one run.
Every run after the first adds `--resume=true`.

```bash
source setup/env.sh            # puts the dataset in data/lerobot/, calibrations in calib/lerobot/
W=/dev/v4l/by-id/usb-Global_Shutter_Camera_Global_Shutter_Camera_01.00.00-video-index0
O=/dev/v4l/by-id/usb-046d_HD_Pro_Webcam_C920_438E8F5F-video-index0
lerobot-record \
  --robot.type=so101_follower --robot.port=/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B91027328-if00 --robot.id=New \
  --robot.cameras="{ wrist: {type: opencv, index_or_path: $W, width: 640, height: 480, fps: 30}, overhead: {type: opencv, index_or_path: $O, width: 640, height: 480, fps: 30} }" \
  --teleop.type=so101_leader --teleop.port=<leader port> --teleop.id=<leader id> \
  --dataset.repo_id=local/act_grasp_v1 \
  --dataset.single_task="Pick up the piece" \
  --dataset.num_episodes=10 \
  --dataset.episode_time_s=20 --dataset.reset_time_s=25 \
  --dataset.push_to_hub=false \
  --display_data=true
```

- The follower's port and id and both camera paths are the 2026-11-21 rig's (section 0). Fill in the leader's port
  (`ls /dev/serial/by-id/`) and its calibration id (`ls calib/lerobot/teleoperators/so_leader/`).
- 640x480 keeps ACT training fast. Check the cameras offer it (`v4l2-ctl -d $W --list-formats-ext`), else use a size
  they do offer, the same for every block.
- **Start each run with the follower resting on its stops** (section 0, rule 1): the connect drops torque.
- **Camera names, resolution and fps must stay the same** in every block and later in testing.
- The reset time (25 s) is when the operator drives to the next hover and the setter re-places the piece. The arm still
  follows the leader during the reset, but nothing is recorded. Make it longer if 25 s is rushed.
- **Start every episode at the hover.** If the episode starts before the operator is there, press Left to re-record.

**Pilot first (5 white-pawn episodes into `local/act_grasp_pilot`).** Run
`python src/policy/act_grasp/check_dataset.py local/act_grasp_pilot --no-schedule`, then check:
- both videos exist, are the right cameras, and are not black or frozen;
- the first frame of each episode is the hover (open, about H, over the square), and the last is the piece lifted and
  still;
- no jumps in the follower's motion.

Only then start `act_grasp_v1`.

## 7. Testing a trained model (the same way every time)

- Start every try from the **IK hover**, then hand control to the policy. The IK runner can't yet stop at a hover and
  exit (its moves end at the parking pose), so for now: hold the arm by hand at the hover over the square with torque
  off (support it, it's limp), then start `grasp_rollout.py`. It connects, sets the goals to where the arm is, turns
  torque on, and the arm holds there. Then it runs the policy. `--limp-after` switches torque off again at the end
  (it asks you to support the arm first), ready for the next try.
- 30 tries: 15 on the held-out squares (e7, c5, f3) and 15 on training squares, with every piece type, both colours and
  mixed offsets.
- Success = piece lifted 2 cm or more and held for 2 s, no neighbour disturbed.
- Log each try: piece, colour, square, offset, success, failure type (missed, knocked over, dropped, hit a neighbour).
- Compare with IK alone (IK's own descend-and-grasp, rung 6) on the same tries.

**Do you need round 2?**
- **Data-scaling check:** train once on the first 5 episodes of every 10-episode block (60 episodes) and once on all
  120. Test both the same way. If 120 is clearly better than 60, more data will still help: record round 2. If they're
  about the same, more of the same won't help much. Look at what fails instead (start states, demo consistency, the
  model).
- **Per-factor failures:** if one piece type, offset or square fails much more than the rest, fill round 2 with more of
  that case.

## 8. Why this design (research)

- **You don't need every combination, but every pair should be covered.** Gao et al. (RSS 2024) found that imitation
  policies combine factors they saw varying separately. Data that changes one factor at a time reached about the
  performance of covering every combination with far fewer changes. Covering everything grows exponentially and they
  call it impractical.
- **Factors that change the grasp motion combine worst**, so they get the most coverage. Gao et al.'s weakest pair was
  object position + table height, because together they required grasps never shown. Here that pair is **piece type ×
  offset**, now fully crossed within every piece type (4 episodes per pair in round 1, 8 after round 2).
- **Policies trained from scratch combine less well.** In Gao et al., real-robot success roughly halved without
  pretraining on prior robot data (59/90 → 28/90). ACT is trained from scratch, which is the main reason for a planned
  round 2. A small VLA pretrained on SO-100/SO-101 data (LeRobot's **SmolVLA**) trains on this same dataset and is the
  fallback if ACT doesn't generalise. Our test stays in the same room, board and cameras, which asks much less of the
  policy than their new-kitchen tests.
- **Variety beats repeats.** Lin, Hu et al. (ICLR 2025) found generalisation grows with the number of different objects
  and environments. More demos of the same setup level off quickly (their recipe: about 50 demos per object-environment
  pair). That's why piece type, colour and neighbours vary inside each block instead of repeating one setup many times.
- **Consistent demos and the wrist camera matter for precision.** Xu et al. (2026) found that the demos needed grow
  faster than exponentially as the required precision nears a floor. A wrist camera lowered that floor, and clear,
  consistent demos mattered more than the expert's success rate. Hence one grasp strategy, slow smooth motion, and only
  successful demos.
- **Scale check:** the original ACT paper got 80 to 90% on fine tasks with about 50 demos, but each task was one setup
  with little variation. 120 to 240 demos spread over 12 piece variants is in line with that once the extra variation
  is accounted for.

Sources: [Gao et al. 2024](https://arxiv.org/abs/2403.05110) · [Lin, Hu et al. 2025](https://arxiv.org/abs/2410.18647)
· [Xu et al. 2026](https://arxiv.org/abs/2607.23108) · [Zhao et al. 2023 (ACT)](https://arxiv.org/abs/2304.13705)

## 9. Fill in on the day

| Item | Value |
|---|---|
| Square size (mm) | 27.25 (board_model.json, nov21) |
| Piece heights (mm) | K 53, Q 50, N 40, B 36, R 33, P 28 (piece_profiles.json, nov21) |
| H used (mm) | |
| Follower calibration file and date | `calib/lerobot/robots/so_follower/New.json` (nov21) |
| Leader port and id | |
| Camera settings locked (focus, exposure, white balance) | |
| Squares swapped for reach | |
| IK hover vs demo start check (section 2) | |

## 10. Coordinating with Andrew (one follower arm, shared)

Recording and Andrew's IK work both need the follower arm, so they can't happen at the same time.

1. **Andrew: lens calibration** (cameras only, about 40 min). Meanwhile: measure the pieces, make the H gauge, calibrate
   the leader, check the `lerobot-record` flags.
2. **Andrew: extrinsics, board model, touch refine** (needs the follower, about 1.5 h). Meanwhile: prep the pieces, set
   up training on the GPU machine.
3. **Round 1 recording** (about 2 h with the pilot). Andrew is off the arm.
4. **Train** (ACT on all 120, plus the 60-episode check) while **Andrew runs the hover ladder** (rungs 0 to 4). He
   records the IK hover joint angles over the 6 training squares for the section 2 check.
5. **Test** IK alone vs IK + policy (section 7). Decide on round 2.

Agree on: the follower calibration (once), H, camera mounts (fixed), and the board (taped, never moved).
