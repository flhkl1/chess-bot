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
| [grasp_rollout.py](grasp_rollout.py) | runs a trained policy on the real follower from the hover, stops once the piece is grasped and lifted, holds the pose, logs the test try. Connects without dropping a holding arm, caps the speed, holds the jaw at contact instead of squeezing |
| [ik_hover_to_lerobot.py](ik_hover_to_lerobot.py) | converts the IK runner's joint log (model angles) at the hover holds into LeRobot units, for the start-pose check |

**IK first.** On 2026-11-21 IK alone picked up and placed the queen (branch `nov21`, `docs/NOV21.md`). Use this only for
piece types IK keeps failing, or for the IK-only vs IK + ACT comparison (PROTOCOL.md section 0).

**Rig of 2026-11-21:** follower id `New`, port and camera paths in `calib/ik_real.json` on `nov21`. Its LeRobot
calibration `calib/lerobot/robots/so_follower/New.json` is only on `nov21`: run from a checkout that has it, or copy it.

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
PORT=/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B91027328-if00
W=/dev/v4l/by-id/usb-Global_Shutter_Camera_Global_Shutter_Camera_01.00.00-video-index0
O=/dev/v4l/by-id/usb-046d_HD_Pro_Webcam_C920_438E8F5F-video-index0
python src/policy/act_grasp/grasp_rollout.py --policy $P --port $PORT --id New --wrist $W --overhead $O --dry-run
python src/policy/act_grasp/grasp_rollout.py --policy $P --port $PORT --id New --wrist $W --overhead $O \
    --closed-is low --i-am-at-the-robot --trial 1 --limp-after
```

- Use the same `--id`, cameras and camera size (640x480 at 30 fps) as the recording.
- Connecting never drops the arm: if any servo holds, torque stays on and LeRobot's settings rewrite is skipped (the IK
  runner's fix). A limp arm (held by hand at the hover) is locked where it is.
- Speed is capped at 1.5 deg per tick (45 deg/s; `--max-step-deg`). Once the jaw meets the piece, the gripper is held at
  the contact reading + 2 units (`--squeeze`), whatever the policy asks.
- `--trial N` prints try N from `eval_schedule.csv` (piece, square, offset), and afterwards asks success / failure type
  and appends to `results/act_grasp/eval_log.csv`.
- ACT runs with temporal ensembling (0.01, as in the ACT paper): one policy call per tick. If it warns that it ran below
  30 Hz, use `--temporal-ensemble 0` (open-loop chunks) or a GPU.
- It stops on its own once the piece is grasped, lifted and held still (see the docstring), at `--max-s`, or on Ctrl-C.
  The arm keeps holding its pose afterwards (torque on).

## 4. Hand-off with Andrew's IK (not wired up yet)

The two programs can't share the serial port. With `confirm_real: false` (nov21) the IK runner already exits with
torque on, and both sides now connect without dropping a holding arm. What's missing is an IK command that stops at
the hover over a square and exits (its moves end at the parking pose), and one that starts a carry from a grasped
piece. Until then, start each try from a hand-held hover (PROTOCOL.md section 7).

Start-pose check (PROTOCOL.md section 2):

```bash
# IK branch checkout, on the arm:
python ik_chess/real/run.py hover-test --squares b7,g7,d4,e5,b2,g2 --slow --execute --record runs/
# here: list the holds, then pick the six hovers in square order
python src/policy/act_grasp/ik_hover_to_lerobot.py --ik-repo ../chess-bot-ik-real <the run's joints.jsonl>
python src/policy/act_grasp/ik_hover_to_lerobot.py --ik-repo ../chess-bot-ik-real <the run's joints.jsonl> \
    --pick 2,3,4,5,6,7 --squares b7,g7,d4,e5,b2,g2 --out ik_hover.csv
python src/policy/act_grasp/check_dataset.py local/act_grasp_v1 --ik-hover ik_hover.csv
```
