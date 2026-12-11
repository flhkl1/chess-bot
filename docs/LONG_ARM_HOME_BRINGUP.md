# Long follower on Jack's home rig: calibration and bring-up runbook (2026-12-03)

The order of work for the first sessions of the LONG follower at Jack's PC, from motors-off checks to the measurements of #400.
Written by an agent; **agents never command the arm** (AGENTS.md): every command below that opens a robot bus is run by Jack, at the robot,
with the 12 V switch in reach. Results go in `docs/LOG.md` (dated) and on the issue each step names.

## Setup facts (Jack, 2026-12-03)

| | |
|---|---|
| Follower | Jack's stock follower `New`, **converted** onto the printed long links (+140 / +150 mm, PLA prototype, 70 mm spring). Same six 12 V STS3215 and the same board `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B91027328-if00`. |
| Follower id | **`so101_long_follower`** (the wrappers' default; any id containing "long" counts). |
| Leader | stock, board `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B90151704-if00`, 5 V supply; recalibrated under the id **`leader`**, the same session and middle pose as the follower. |
| Board | the small folding board (27.25 mm squares, 2.1 mm hinge gap between ranks 4 and 5, measured on the stock rig 2026-11-21). **First sessions: the exact board, overhead/side cameras and placement of the stock short arm, unchanged** (Jack, 2026-12-03); only the arm changes. The board model is still re-measured in the long arm's base frame before any board-related step. |
| Software | worktree `~/Desktop/chess/chess-bot-long-arm`, branch `jack/long-arm-bringup` (from main e4d0d692); `.venv` there is a symlink to `../chess-bot/.venv-rocm` (LeRobot 0.6.1). `source setup/env.sh` in it sets `HF_LEROBOT_CALIBRATION` to this worktree's `calib/lerobot/`, so the new calibration files land in the branch. |
| Backups | every calibration file that existed before today (LeRobot cache and the four checkouts' `calib/lerobot/`): `~/Desktop/chess/backups/lerobot-calibration-20261203/` (13 files, `SHA256SUMS`). |

**The id `New` is dead for this arm.** Never connect the converted follower under `New`: LeLab's robot "New", the ik-real / ik-old / act-grasp configs
(`robot_id: New`, stock residuals) and `lerobot-calibrate ... --robot.id=New` would find the servo registers different from `New.json` and offer to write
`New.json` back, which puts the stock limits into the servos (shoulder_lift `range_min` 824 = 108 deg back from the middle pose, far past the spring post).
The same holds for the leader after its recalibration: to use the stock-arm tools with the leader again, write its old file back first
(`lerobot-calibrate --teleop.type=so101_leader --teleop.port=$LEADER --teleop.id=New`, then press ENTER to use the file).

## Rules that hold for every step

- Teleop and recording ONLY through `src/robot/arms/leader_stock/teleop_long.py` / `record_long.py`, in three stages (`--dry-run`, `--check-only`, live `--i-am-at-the-robot`). Never `lerobot-teleoperate` / `lerobot-record`.
- **No IK player** (`ik_chess/real`, `run.py`) on the long arm (#407). Never apply the stock arm's `joint_residual` or `calib/ik_real.json` to it.
- Powered shoulder_lift stays at or above **-55 deg** from the middle pose (about 49 deg back from straight up; the pin stack touches the upper-arm plates at -60).
- **Until the spring slack point Lp is measured (step 11), no hand or teleop move above +75 deg lift** (the upper arm about 10 deg above horizontal, pointing forward; #400 F).
- No fast motion until T11 passes (step 6). Speeds are not carried over from the stock rig: the stock rig's `max_speed_rad_s` / `--slow` settings belong to the IK runner, which does not run here.
- LeRobot's connect runs `configure()`, which drops the torque for a moment: connect only with the arm resting on its stops or held by hand (#143).

Shell prelude for every step (each new terminal):
```bash
cd ~/Desktop/chess/chess-bot-long-arm && source setup/env.sh
LEADER=/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B90151704-if00
FOLLOWER=/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B91027328-if00
```

## 1. Motors-off hand checks (manual Bag 9, #400 A), before the 12 V goes on

- [ ] Every joint end to end by hand, slowly: nothing pulls, nothing rubs, no cable goes tight; the spring never touches the plate, a cable or a servo. Shoulder_lift: back only to the first contact (post or pin stack), forward only to about 10 deg above horizontal (the +75 rule above).
- [ ] Upper arm about 49 deg back from straight up, elbow folded: at least **2 mm** between the bracket's pin stack and the upper-arm plates (manual 6.7). Look at the arm-pin nut end too.
- [ ] The wrist camera's USB cable reaches the whole range without pulling.
- [ ] Shoulder bracket screws as decided in #427 (2 of 4 top horn screws plus all 4 bottom; note whether the 2 are opposite or adjacent); thread locker on both pin nuts, nuts snug only.
- [ ] Base clamped (two C-clamps on the rear side ears, printed shoes, cork-rubber mat): the T11 force check is step 6, but nothing is powered unclamped.
- [ ] The follower has its own **12 V** supply; no 5 V supply on its bus. Same-direction cables (pin 1 to pin 1).

## 2. Power and ports (read-only checks)

Plug the follower's 12 V and both USB cables. Then:
```bash
ls -l /dev/serial/by-id/                                   # both ...5B90151704 (leader) and ...5B91027328 (follower)
python src/robot/motors/bus_health.py $FOLLOWER --tries 10  # read-only: ids 1-6 at 10/10, about 12.2 V
python src/robot/motors/bus_health.py $LEADER --tries 10    # ids 1-6 at 10/10, about 5.4 V
```

## 3. Calibrate the leader (id `leader`)

```bash
lerobot-calibrate --teleop.type=so101_leader --teleop.port=$LEADER --teleop.id=leader
```
1. It disables the torque (the leader is always limp). Put it in the **middle pose of the LeRobot SO-101 guide** (the same pose you used on 2026-11-09) and press ENTER.
2. Sweep every joint except wrist_roll end to end (LeRobot 0.6.1 does not record wrist_roll: it stores 0-4095), then press ENTER.
3. File: `calib/lerobot/teleoperators/so_leader/leader.json`.

## 4. Calibrate the long follower (id `so101_long_follower`)

Start with the follower **resting on its stops** (or held by hand). Clear the area: the long forearm reaches about 290 mm further than before.
```bash
lerobot-calibrate --robot.type=so101_follower --robot.port=$FOLLOWER --robot.id=so101_long_follower
```
1. On connect, LeRobot writes its settings with the torque off and switches it on (the arm holds where it is), then the calibration switches the torque **OFF**: from that moment the arm is limp. Support it.
2. Hold it in the **same middle pose as the leader** and press ENTER (one hand on the arm, one on the keyboard; the spring carries part of the weight).
3. Sweep, gently, never forcing a stop:
   - **shoulder_lift: back only until the first contact with the spring post (or the pin stack), forward only to about 10 deg above horizontal** (+75 deg from the middle pose). LeRobot writes the swept range into the servo's own position limits, so the servo itself then stops at the post and at +75. After Lp is measured (step 11) the forward limit can be raised by recalibrating;
   - shoulder_pan, elbow_flex, wrist_flex, gripper: end to end; sweep pan with the arm folded so the long forearm does not hit the cameras or their poles; sweep the elbow with the upper arm raised so the gripper does not hit the table;
   - then press ENTER. The torque stays OFF when the command exits: lower the arm onto its stops.
4. File: `calib/lerobot/robots/so_follower/so101_long_follower.json`. **Never edit it by hand** (and never lower shoulder_lift's `range_min`).

## 5. Verify the calibration (the agent checks the files; Jack runs the read-only readouts)

Files (no hardware):
- both files exist with the right ids; servo ids 1-6 in the standard order;
- follower shoulder_lift `range_min` = the post at about **-60 deg** from the middle pose (accept -57 to -63; outside that, the middle pose was off: redo step 4), `range_max` about +75 (well below the stock stop at about +106);
- joints the conversion did not touch (pan, wrist_flex, gripper) cover about the same degrees from the middle pose as `New.json` of 2026-11-09 (same servos, same stops): a shift of several degrees on all of them means a different middle pose;
- the leader's ranges in degrees from the middle pose about as in the leader's `New.json`;
- the wrapper's offsets (`teleop_long.LongFollowerMap`) computed from the two files. On Jack's arms the leader and follower ranges differ by up to about 10 deg per joint (see the 2026-11-09 files), so offsets of several degrees on pan, elbow or wrist are expected and harmless: the offset maps raw tick to raw tick. The real check is stage 2.

On the arm (read-only, never writes, never touches the torque):
```bash
python src/robot/arms/leader_stock/read_long.py --port $FOLLOWER             # registers vs the file: "ok" on every joint; torque 0 after calibration
python src/robot/arms/leader_stock/read_long.py --port $LEADER --leader
```
Then commit `calib/lerobot/` on the branch and push.

## 6. T11 base hold-down, steps 1-5 (`docs/USER_CHECKLIST.md` section 4, manual 8.4): before any live motion, and no fast motion until it passes

Pan servo unpowered. Clamp force on the bathroom scale (PASS at least **86 kgf** per clamp; 34-85 LIMITED; under 34 FAIL), shoe and ear torch check, lift 20 kgf for 10 min (< 0.3 mm), slide 5 kgf (< 0.5 mm), rock. Record the shoe ear share. Then
```bash
python src/robot/analysis/after_session.py clamp --kgf <kgf> [--share <share>]
```
and post the numbers on #61.

## 7. teleop_long stage 1: dry run (the follower is never connected)

```bash
python src/robot/arms/leader_stock/teleop_long.py --leader-port $LEADER --dry-run
```
Check the printed offsets against the ones computed in step 5. Move the leader by hand and watch the commands; push its shoulder back past -55 deg and see the `[clip]` line; push it forward past +75 and see the other clip. Ctrl-C.

## 8. teleop_long stage 2: check-only (live connection, read-only)

Hand-pose both arms in the same READY pose (the follower is limp: hold it there; it holds READY once connected). Then
```bash
python src/robot/arms/leader_stock/teleop_long.py --leader-port $LEADER --follower-port $FOLLOWER --check-only --i-am-at-the-robot
```
It prints follower minus command per joint and the suggested `--trim`. **Above about 2 deg on any joint: stop and recalibrate** that arm. The follower stays energised holding the pose when it exits (`disable_torque_on_disconnect=False`): support it and switch the 12 V off to make it limp.

## 9. teleop_long stage 3: live, slow

Follower resting on its stops or held, workspace clear, hand on the 12 V switch:
```bash
python src/robot/arms/leader_stock/teleop_long.py --leader-port $LEADER --follower-port $FOLLOWER --i-am-at-the-robot [--trim JOINT=DEG ...]
```
From READY, one joint at a time and slowly, then a move without pieces. Watch the follower's gripper. Ctrl-C stops; read the clip summary and `teleop_long_clips.jsonl`.
Then **T11 step 6** (lift test with the pan powered and holding READY; re-measure the clamp force).

## 10. Hover check and corner touches, recorded (#8, #402)

Board placed with the **pan axis 80-100 mm from the near edge of the squares** (rank 1's outer edge, not the frame; #400 A, checked in sim for the 57 mm board only: the small board's placement is not simulated yet), measured from the cameras first (step 13).
Cameras: the C920 and the Sonix are on USB today; check the indexes with `ls -l /dev/v4l/by-id/` (the first `video-index0` node of each camera). The global-shutter wrist camera is not plugged in at the moment.
```bash
python src/robot/arms/leader_stock/record_long.py --leader-port $LEADER --follower-port $FOLLOWER --dataset-repo-id local/long_hover_20261203 \
    --task "hover 2 cm above a1, h1, a8, h8, e4" --overhead <index> --num-episodes 1 --episode-time-s 120 --dry-run
#   then the same with --check-only --i-am-at-the-robot, then with --i-am-at-the-robot (records)
```
Fingertip 2 cm above a1, h1, a8, h8, e4, pausing a few seconds over each, no pieces on the board. Then the corner touches and the wrist probe of `docs/REAL_CHECK_WRIST_PROBE_LONG.md` (episode 0 = the corner touches, the IK player's future board model, #407). Gripper never closes in the probe.
First pick and place by teleop only (a pawn and a knight, recorded the same way: the joint traces show how far the arm drops when the jaws open, #415/#414).

## 11. Spring slack point Lp (#400 D, under 2 min), before any move above +75

Arm limp (switch the 12 V off with the arm supported, then on again: the servos boot with the torque off), spring hooked, arm held by hand, never commanded.
```bash
python src/robot/arms/leader_stock/read_long.py --port $FOLLOWER --watch shoulder_lift     # read-only live angle
```
From rest, raise the upper arm slowly by hand until the spring JUST goes straight and taut (the sideways wiggle stops). Hold it there, read the "from mid" angle, measure pin to pin with calipers (outside jaws across the two bolt shanks minus 5.0 mm, or inside jaws plus 5.0 mm). Expected about **62.6 mm at about -26 deg** (73.8 mm at about -13 deg if the old README is right). Then
```bash
python src/robot/analysis/after_session.py pin --slack-mm <mm> --slack-lift-deg <deg>      # add --apply to write spring_measured.json
```
Post both numbers on PR #399 / #136. Optional: the pin distance with the arm upright (expect 86.9 mm).

## 12. Gains, camera mass, the rest of #400 D

- **Gain test** (`docs/REAL_CHECK_GAINS.md` section 4, #141; the stock-arm half cannot be done here any more: Jack's stock follower is now this arm): `python ik_chess/real/servo_scan.py --out calib/servo_scan_long_before.json` (read-only), then `python ik_chess/real/set_gains.py --joints shoulder_lift,elbow_flex --p 32 --d 64 --dry-run` with the arm limp and supported. Both tools take the port from `calib/ik_real.json` (Jack's stock config, `port` = this same follower board): they read only raw registers, no stock residuals.
- **Wrist camera + mount: weigh it** (g), then `python src/robot/analysis/after_session.py camera --grams <g>` (the sim assumes 35 g).
- Follower backlash and spline slip (#71): `python src/robot/analysis/after_session.py joint --joint <j> --play-mm <mm> --radius-mm <mm> [--slip-deg <deg>]`.
- Pawn grip test (`docs/REAL_CHECK_PAWN_GRIP.md`), servo temperature after 10 min near full reach (warm, not hot), T5 creep at 160 mm pin distance (not at the hard stop).

## 13. The board in the new rig (measured from the cameras, never assumed)

The arm moved, so the 2026-11-21 board model and camera extrinsics (stock rig, arm on a book, `arm_raise` 43.1 mm) do not carry over; intrinsics do, if the cameras were not refocused.
Measure the board pose and square size again from both fixed cameras (`docs/board_geometry.md` B), and the pieces again with `ik_chess/real/measure_pieces.py` if the set changes. Note: on the small board the long arm's
jaws are wide for 27 mm squares (`docs/USER_CHECKLIST.md` section 5 says to report squares under about 45 mm on #5); check neighbouring pieces in the first picks.
