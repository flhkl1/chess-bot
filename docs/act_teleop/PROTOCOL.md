# ACT grasp demos: teleop data collection protocol (v3)

Goal: teleoperated demos of one skill, **"from the IK hover over a piece, grasp it and lift it"**, used to train one
grasp policy (ACT, or SmolVLA, from the same dataset) for every piece type and position in the square.

**Why ACT is only the grasp.** On 2026-11-21 the IK runner (branch `nov21`, `docs/NOV21.md`) found the piece with the
fixed cameras (YOLO + the measured piece sizes), aimed at where it actually stands, and picked and placed the queen
cleanly. Where IK failed was the grasp itself on the other piece types and on pieces off the square
centre. So IK does everything up to the hover, the learned policy does the grasp from there, and IK carries and places.

The episode-by-episode plan is in [episode_schedule.csv](episode_schedule.csv): round 1 = episodes 1 to 120,
round 2 = 121 to 240, in recording order, with a `done` column to tick. The 30 test tries are in
[eval_schedule.csv](eval_schedule.csv). The code is in [src/policy/act_grasp/](../../src/policy/act_grasp/README.md),
on branch `act-grasp-nov21` (= `nov21` + these tools), which is where you run everything.

## 0. The rig and the rules

**Jack's rig of 2026-11-21**, all values in `calib/ik_real.json` on this branch:

| | Value |
|---|---|
| Follower | stock SO-101, LeRobot id **`New`** (calibration `calib/lerobot/robots/so_follower/New.json`) |
| Cameras | C920 overhead, Sonix side (`diagonal`), global-shutter wrist (by-id paths in `ik_real.json`) |
| Board | 27.25 mm squares, 2.1 mm hinge gap between ranks 4 and 5, rank 8 nearest the arm |
| Pieces (height) | king 53, queen 50, knight 40, bishop 36, rook 33, pawn 28 mm |

**Rules from that day:**
1. **Never use `lerobot-record` or `lerobot-teleoperate` here.** Their connect turns torque OFF on every servo first, so
   an arm holding the IK hover falls (it did). `record_from_hover.py` and `grasp_rollout.py` go through the runner's
   driver, which keeps torque on.
2. **Move the leader slowly.** After the hand-over the teleop works like lelab's: the leader's reading goes straight
   to the follower with no speed limit. The wrist overloads at about 90 deg/s and the servo then switches its torque
   off. `--max-speed-deg-s 45` brings a per-joint limit back.
3. **Don't squeeze.** The gripper is position controlled: closing the leader past the piece makes the follower squeeze
   harder and harder (the queen shot out of the jaws). Close the leader until the jaws touch the piece, then stop.
4. **Grip below the head.** Pads on the queen's rounded crown slipped and it fell. Grip around these heights above the
   board (`nov21-int`'s measured grasp heights): pawn 17.5, knight 17.5, bishop 22.5, rook 20, queen 27.5,
   king 37.5 mm.

Camera settings are handled for you: the recorder and the rollout use the runner's cameras, which set the locked
exposure and white balance on every open and apply the colour correction in `calib/camera_color.json`.

## 1. What one episode is

```
 IK (automatic, not recorded)        | hand-over  | episode (recorded)                        | reset (not recorded)
 find the piece (YOLO), hover       | leader     | open, descend, grip, lift ~5 cm,          | setter holds the piece,
 over where it stands                | matched    | hold 1 s, Enter                           | Enter: jaw opens, arm clears
```

| | Definition |
|---|---|
| **Start** | Wherever IK leaves the arm: the closed jaw 92 mm above the board, over the piece's YOLO position (the point the runner's `relocate` grasps at), at the jaw heading IK chose. The runner's wrist re-centring is added only if `wrist_refine` is true in `calib/ik_real.json` (it is false now). Exactly the pose the policy will start from at test time |
| **Hand-over** | The leader moves with the arm during the IK hover (its own servos, hands off it meanwhile) and holds at the follower's pose. The operator takes it in hand, Enter: once every joint is within 6 deg (gripper 15 units) for half a second, it goes limp and teleop starts at once, so the follower never jumps (`--manual-match`: the operator matches it by hand, gaps on screen) |
| **Motion** | Open the jaw, descend to the piece's grip height (rule 4), shift sideways as needed, close **until the jaws touch, no further**, lift straight up. Slow and smooth. Same strategy every episode |
| **End** | Piece about 5 cm above the board, held still for about 1 s, then **Enter**. **No placing**: the episode ends with the piece in the air |
| **Keep** | Successful grasps only (`Y`). Anything else: `r` (redo), which starts the same row again from the IK hover |
| **Reset** | Automatic, not recorded: the setter holds the piece, Enter, the jaw opens into their hand, and the arm lifts straight up to the hover height and goes to the ready pose, clear of the cameras (the leader follows). The setter then places the next row's piece (a redo: the same row again) and IK takes over. `--teleop-reset`: the operator puts the piece down, opens and lifts clear by hand |
| **Length** | Usually 8 to 15 s. Cap: 20 s |

## 2. Why this shape

**Start from the real IK hover.** At test time IK hovers and hands over to the policy, so every demo starts from that
same automatic hover, with the same small errors IK makes. A redo also restarts from the IK hover, so no demo starts
from a hand-placed pose.

**No placing in the same episode.** IK carries the piece to another square and places it. Picking up and setting down on
the **same** square would teach a behaviour the robot never uses, and placing a piece already centred in the jaw needs
less precision. If IK placement turns out sloppy, train a separate place skill later.

**How the policy stops at test time.** ACT has no "done" signal. `grasp_rollout.py` decides: the jaw has met the piece
(it stops following the closing command), the arm has lifted, and every joint has been still for 0.5 s. The 1 s hold at
the end of every demo teaches the policy to stay still there. Once the jaw touches, the rollout also holds the gripper
command just past the contact point, so the policy can't squeeze.

**Offsets still matter even though IK aims at the piece.** The hover is over the piece's YOLO position, but that is
1 to 4 mm off on this rig, and where the piece sits in its square changes how close the jaws come to the neighbouring
squares and the arm's pose for the descent. Off-centre pieces were where IK's grasp failed.

## 3. What varies, and how much

| Factor | Values | Why |
|---|---|---|
| Piece type | pawn, rook, bishop, queen, king, knight: **20 each per round** | Each type looks and grasps differently |
| Colour | white, black: 10 each per piece | The wrist camera sees them very differently |
| Offset inside the square | centre, or about 5 mm (1/5 of a 27.25 mm square) toward the arm, away, left, right | Matches IK error. Teaches it to centre |
| Neighbours | pieces (pawns are fine) on the left and right squares, or none | Fingers must not hit pieces next to it |
| Square | 6 training squares: **b7, g7** (near), **d4, e5** (middle), **b3, g2** (far; b3 replaced b2, whose hover is out of reach) | Covers the reach and the base rotation. Corners and centre, so the test squares fall in between |
| Knight facing | toward the arm, away, left, right | The grasp changes with direction |

**Held-out squares, never recorded:** e7, c5, f3. Use them only for testing (section 7).

**How the 20 per piece are built:** 5 offsets × 2 colours × 2 neighbour settings = 20, so within each piece type every
combination of those three appears exactly once. Squares are spread so every piece meets every square 3 or 4 times.
Every pair of factor values appears at least 3 times in round 1 and at least 6 times after round 2. That's what
matters (section 8). The full set of combinations (6 × 2 × 6 × 5 × 2 = 720) isn't needed.

Orientation reminder: the robot plays black, so **rank 8 is nearest the arm** and rank 1 is farthest. The reach map of
2026-11-21 (`runs/reach_queen_d5.txt`) has all six training squares reachable. If a hover fails on one, swap in the
nearest reachable square and note it in the CSV.

## 4. How many, in what order

| | Episodes | When |
|---|---|---|
| Pilot | 5 (throwaway dataset) | First, about 10 min |
| **Round 1** | **120** (episodes 1 to 120) | About 2 hours (about 1 minute per episode with IK's find and hover) |
| Round 2 | 120 more (121 to 240), same design | After testing the round 1 model, **if** it misses. Section 7 says how to decide |

Round 2 may change: if one piece type or offset fails much more than the rest, swap some round-2 rows for more of that
case instead of recording the same mix again.

## 5. Before recording (one-time)

1. **The follower's calibration (`New.json`) stays as it is.** The demos store joint angles in its units and IK uses it
   too. Nobody re-runs `lerobot-calibrate` on the follower from now on.
2. **The leader needs its LeRobot calibration** on the recording machine (`lerobot-calibrate --teleop.type=so101_leader
   ...`, once, if it isn't calibrated yet). Note its port (`ls /dev/serial/by-id/`) and id.
3. **Cameras stay where they are**: the IK calibration (extrinsics, hand-eye) depends on them too. Board taped down.
4. **Light:** the room light you'll test in. No moving shadows, no window behind the board.
5. `source setup/env.sh` in every shell, from this branch's checkout.

## 6. Recording

**Roles (3 people)**

| Role | Does |
|---|---|
| Operator | Takes the leader at the hand-over, does the grasp. Switch operators between blocks of 10, not mid-block |
| Setter | Takes the piece from the jaw at the reset, reads the row the script prints, places the piece (square, offset, knight facing, neighbours), ticks `done` in the CSV |
| Keyboard / safety | Presses Enter at the prompts, `Y` / `r` after each demo, watches the arm, hand near the power switch |

```bash
source setup/env.sh
python src/policy/act_grasp/record_from_hover.py --dry-run        # find + hover per row, no leader, nothing recorded
python src/policy/act_grasp/record_from_hover.py --leader-port /dev/serial/by-id/<leader> --leader-id <id> \
    --dataset local/act_grasp_v1 --i-am-at-the-robot
```

- It picks up at the dataset's next row by itself (dataset episode `k` = CSV row `k + 1`), so stopping (`q` at the
  "place it" prompt) and restarting later is fine.
- If the cameras call the piece something else, it uses the schedule's type and says so. If they find nothing on the
  square, it hovers over the square centre and warns you: check the piece is placed, then `r` if needed.
- The hover follows the runner's config. `--wrist` forces the wrist re-centring on; if you use it, use it for every
  demo and every test try, so the start is always the same. `--slow` runs the IK moves at x0.25.

**Pilot first:** the same command with `--dataset local/act_grasp_pilot`, 5 episodes (`q` after the fifth), then
`python src/policy/act_grasp/check_dataset.py local/act_grasp_pilot --no-schedule` and check:
- the flags it prints (an episode that never held still, a gripper that never closed);
- the videos (`lerobot-dataset-viz --repo-id local/act_grasp_pilot --episode-index 0`): all three cameras, not frozen, the
  first frame at the hover over the piece, the last with the piece lifted and still.

Only then start `act_grasp_v1`. Pace: IK's find and hover add about 20 to 30 s per episode, so plan about 1 minute per
episode, about 2 hours for round 1 with breaks.

## 7. Testing a trained model (the same way every time)

```bash
P=outputs/act_grasp/full/checkpoints/last/pretrained_model
python src/policy/act_grasp/grasp_rollout.py --policy $P --trial 1 --dry-run              # hover + policy, nothing sent
python src/policy/act_grasp/grasp_rollout.py --policy $P --trial 1 --closed-is low --i-am-at-the-robot
```

- Each try: the setter places the piece as `eval_schedule.csv` row N says, IK finds it and hovers over it, then the
  policy grasps. It stops by itself once the piece is grasped, lifted and still, then asks success / failure type and
  appends to `results/act_grasp/eval_log.csv`. The arm keeps holding the piece (IK carrying it on is not wired up yet).
- 30 tries: 15 on the held-out squares (e7, c5, f3) and 15 on training squares, every piece type, both colours,
  mixed offsets.
- Success = piece lifted 2 cm or more and held for 2 s, no neighbour disturbed.
- Compare with IK alone (`run.py relocate --from SQ --to SQ2 --execute`) on the same tries.

**Do you need round 2?**
- **Data-scaling check:** train once on the first 5 episodes of every 10-episode block (60 episodes) and once on all
  120. Test both the same way. If 120 is clearly better than 60, more data will still help: record round 2. If they're
  about the same, more of the same won't help much. Look at what fails instead (demo consistency, the model).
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
| Square size (mm) | 27.25 (board_model.json) |
| Piece heights (mm) | K 53, Q 50, N 40, B 36, R 33, P 28 (piece_profiles.json) |
| Follower calibration | `calib/lerobot/robots/so_follower/New.json` (never recalibrated) |
| Leader port and id | |
| Squares swapped for reach | b2 -> b3 (the hover over b2 passed a joint limit and the workspace box, 2026-11-21) |
| Gripper direction (check_dataset.py: closing goes low / high) | |

## 10. Order of the day

1. `hover_piece.py --square d5` on a few pieces: the hover over the found piece works on this branch.
2. Pilot (5 demos), `check_dataset.py`, look at the videos.
3. Round 1 (120 demos), operators switching every block of 10.
4. Train ACT on all 120 and on the 60-episode subset (`train_act.sh`, `train_act.sh --half`).
5. Test both (30 tries each, section 7) against IK alone. Decide on round 2.
