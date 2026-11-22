# ACT grasp: learned grasp from the IK hover

IK (the runner in `ik_chess/real`) finds the piece with the fixed cameras (YOLO + the measured piece sizes) and hovers
the closed jaw over where it stands (plus the runner's wrist re-centring if `wrist_refine` is on in
`calib/ik_real.json`; it is off now). A small learned policy (ACT, or SmolVLA as the fallback) does
the grasp from there: open, descend, grip, lift. On 2026-11-21 IK picked and placed the queen cleanly; its grasp failed
on the other piece types and on off-centre pieces, which is what the policy is for. How to record the demos is in
[docs/act_teleop/PROTOCOL.md](../../../docs/act_teleop/PROTOCOL.md).

Branch `act-grasp-nov21` = Jack's `nov21` + these tools (+ `Session.hover_piece` and an `xy` option on
`Twin.plan_hover`). Run everything from this checkout's root after `source setup/env.sh`.

Status: code only. Nothing here has run on the arm, with LeRobot installed, or with the runner's MuJoCo twin. The
hardware-free parts are tested (`tests/test_act_grasp.py`).

| File | What |
|---|---|
| [ikbridge.py](ikbridge.py) | one runner session on the real arm: find the piece, hover over it (wrist re-centre per the config), follower joints (LeRobot units) in, rate-limited commands out, the camera frames (runner's colour-corrected cameras, 640x480). Shared by the recorder and the rollout so both see the same start and images |
| [hover_piece.py](hover_piece.py) | find + hover over one piece and stop there holding: check the start pose on its own |
| [record_from_hover.py](record_from_hover.py) | the demo recorder: per CSV row, IK hover, leader hand-over (no jump), record the grasp, keep / redo, reset |
| [schedule.py](schedule.py) | the 240-demo schedule and the 30 test tries (`docs/act_teleop/*.csv`), recording blocks, episode subsets |
| [check_dataset.py](check_dataset.py) | checks a recorded dataset: length, hold at the end, gripper closed, start poses, gripper direction |
| [train_act.sh](train_act.sh) | `lerobot-train` for ACT (or SmolVLA), full or the 60-episode check, with resume |
| [grasp_rollout.py](grasp_rollout.py) | a test try: IK hover, then the policy grasps; stops once grasped, lifted and still; holds the jaw at contact (no squeeze); logs the result |
| [ik_hover_to_lerobot.py](ik_hover_to_lerobot.py) | converts a runner joint log to LeRobot units (not needed now that demos start from the IK hover; kept for debugging) |

## 1. Check the hover

```bash
python src/policy/act_grasp/hover_piece.py --square d5 --piece queen
```

## 2. Record (PROTOCOL.md section 6)

```bash
python src/policy/act_grasp/record_from_hover.py --dry-run
python src/policy/act_grasp/record_from_hover.py --leader-port /dev/serial/by-id/<leader> --leader-id <id> \
    --dataset local/act_grasp_v1 --i-am-at-the-robot
python src/policy/act_grasp/check_dataset.py local/act_grasp_v1
```

`check_dataset.py` prints which way the gripper reading goes when closing (needed by the rollout's `--closed-is`) and
flags episodes to redo.

## 3. Train

```bash
bash src/policy/act_grasp/train_act.sh --dry-run      # print the command
bash src/policy/act_grasp/train_act.sh                # all of act_grasp_v1 -> outputs/act_grasp/full
bash src/policy/act_grasp/train_act.sh --half         # first 5 of every block (60 episodes) -> outputs/act_grasp/half
bash src/policy/act_grasp/train_act.sh --resume full  # continue from the last checkpoint
```

Defaults: 60k steps, batch 8, a checkpoint every 10k steps, LeRobot's ACT defaults (the ACT paper's). SmolVLA:
`--policy smolvla` (needs `pip install 'lerobot[smolvla]'`). GPU jobs on the team laptop go through `dibs`.

## 4. Test (PROTOCOL.md section 7)

```bash
P=outputs/act_grasp/full/checkpoints/last/pretrained_model
python src/policy/act_grasp/grasp_rollout.py --policy $P --trial 1 --dry-run
python src/policy/act_grasp/grasp_rollout.py --policy $P --trial 1 --closed-is low --i-am-at-the-robot
```

- Speed: at most 1.5 deg per joint per tick (45 deg/s; `--max-step-deg`). The wrist overloads at ~92 deg/s.
- Once the jaw meets the piece, the gripper command is held at the contact reading + 2 units (`--squeeze`).
- ACT runs with temporal ensembling (0.01). If it warns it ran below 30 Hz, use `--temporal-ensemble 0` or a GPU.

## Not done yet

- **IK carrying the grasped piece on.** The runner's planner starts every move from the parking pose with an empty jaw;
  a "carry from here with the piece in the jaw" plan is the next piece of IK work. Until then a try ends with the piece
  held in the air.
- **The 2-unit squeeze** is a guess: tune it on the first live tries.
