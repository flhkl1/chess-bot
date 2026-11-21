# ACT grasp: learned pick from the IK hover

IK hovers the gripper over a square. A small learned policy (ACT, or SmolVLA as the fallback) does the last few
centimetres: centre on the piece, close, lift. Then IK takes over again to carry and place. How to record the demos,
and why the dataset looks the way it does, is in [docs/act_teleop/PROTOCOL.md](../../../docs/act_teleop/PROTOCOL.md).

Status: code only. Nothing here has been run on the arm or with a real dataset yet. The scripts follow LeRobot 0.6.1's
API (checked against its source), and the hardware-free parts are tested (`tests/test_act_grasp.py`).

| File | What |
|---|---|
| [schedule.py](schedule.py) | generates [episode_schedule.csv](../../../docs/act_teleop/episode_schedule.csv) (240 demos, 2 rounds) and [eval_schedule.csv](../../../docs/act_teleop/eval_schedule.csv) (30 test tries); lists the recording blocks; picks episode subsets |
| [check_dataset.py](check_dataset.py) | checks a recorded dataset against the protocol (length, hold at the end, gripper closed, start poses) and compares demo starts with the IK hover |
| [train_act.sh](train_act.sh) | `lerobot-train` for ACT (or SmolVLA) on the demos, full or the 60-episode check, with resume |
| [grasp_rollout.py](grasp_rollout.py) | runs a trained policy on the real follower from the hover, stops once the piece is grasped and lifted, holds the pose, logs the test try |

Always `source setup/env.sh` first (datasets in `data/lerobot/`, calibrations in `calib/lerobot/`).

## 1. Record (PROTOCOL.md sections 5 and 6)

```bash
python src/policy/act_grasp/schedule.py blocks        # which CSV rows / dataset episodes each block of 10 covers
```

After the pilot, and after every few blocks:

```bash
python src/policy/act_grasp/check_dataset.py local/act_grasp_pilot --no-schedule
python src/policy/act_grasp/check_dataset.py local/act_grasp_v1
```

It prints which way the gripper reading goes when closing (needed by the rollout), the flagged episodes (re-record
those rows), and the start pose per square. The dataset's episode `k` is CSV row `k + 1`, which holds as long as the
blocks are recorded in order into one dataset and failed tries are re-recorded with Left arrow.

## 2. Train

```bash
bash src/policy/act_grasp/train_act.sh --dry-run      # print the command
bash src/policy/act_grasp/train_act.sh                # all of act_grasp_v1 -> outputs/act_grasp/full
bash src/policy/act_grasp/train_act.sh --half         # first 5 of every block (60 episodes) -> outputs/act_grasp/half
bash src/policy/act_grasp/train_act.sh --resume full  # continue from the last checkpoint
```

- Defaults: 60k steps, batch 8, a checkpoint every 10k steps, LeRobot's ACT defaults (the ACT paper's: chunk of 100
  actions = 3.3 s, ResNet-18 ImageNet backbone, VAE). About 43k frames at batch 8 is about 11 passes over the data.
  Test the 30k checkpoint early: `outputs/act_grasp/full/checkpoints/030000/pretrained_model`.
- On the team laptop, GPU jobs go through `dibs` (CONTRIBUTING.md section 4), and the lid stays open.
- SmolVLA fallback: `--policy smolvla` (starts from `lerobot/smolvla_base`, needs `pip install 'lerobot[smolvla]'`).

## 3. Test on the arm (PROTOCOL.md section 7)

Stock follower only (it refuses an id containing `long`). A person at the robot, hand on the power switch.

```bash
P=outputs/act_grasp/full/checkpoints/last/pretrained_model
python src/policy/act_grasp/grasp_rollout.py --policy $P --port /dev/ttyACM0 --id follower --wrist 2 --overhead 0 --dry-run
python src/policy/act_grasp/grasp_rollout.py --policy $P --port /dev/ttyACM0 --id follower --wrist 2 --overhead 0 \
    --closed-is low --i-am-at-the-robot --trial 1
```

- Use the same `--id`, camera indices and camera size (640x480 at 30 fps) as the recording.
- `--trial N` prints try N from `eval_schedule.csv` (piece, square, offset), and afterwards asks success / failure type
  and appends to `results/act_grasp/eval_log.csv`.
- ACT runs with temporal ensembling (0.01, as in the ACT paper): one policy call per tick. If it warns that it ran below
  30 Hz, use `--temporal-ensemble 0` (open-loop chunks) or a GPU.
- It stops on its own once the piece is grasped, lifted and held still (see the docstring), at `--max-s`, or on Ctrl-C.
  The arm keeps holding its pose afterwards (torque on).

## 4. Hand-off with Andrew's IK (not wired up yet)

The two programs can't share the serial port. The plan: the IK runner hovers and exits **with torque on**, then
`grasp_rollout.py` runs, then the IK runner reconnects to carry and place. Check that the `ik-real` runner leaves torque
on when it exits before chaining them. Until then, put the arm at the hover with IK (or teleop) and start the rollout
by hand.

For the start-pose check (PROTOCOL.md section 2), save the follower's readings at the IK hover over each training square
in a CSV (`square,shoulder_pan.pos,...,gripper.pos`, LeRobot follower degrees) and run
`check_dataset.py local/act_grasp_v1 --ik-hover that.csv`.
