# The long leader arm (REQUIRED, upper arm +140 mm and forearm +150 mm links)

Any change to the follower's geometry needs the same change on the leader, because LeRobot teleoperation copies **joint angles**, not tool positions
(user, 2026-11-18). So the long leader is **required**, not optional: print the two long links (upper arm +140 mm, forearm +150 mm, `LENGTHENING.md`) a second time.

> **Assumption (user, 2026-11-17): "I have all 12V servos for everything", read as the leader too.** So the leader's six servos are taken to be 12 V STS3215, 30 kg*cm, magnetic encoder, metal gear (presumably 1/345; check the label), not the official mixed-ratio 7.4 V set. If that is wrong, tell us and the old droop analysis and the 7.4 V notes below apply.

## Verified against the official files (SO-ARM100 `a758567`, 2026-11-18)

I split `STL/SO101/Leader/Prusa_Leader_SO101.stl` and `STL/SO101/Follower/Prusa_Follower_SO101.stl` into their bodies and compared them with the
individual part STLs by volume and surface area (`tools/` scripts; to 0.1 mm^3 and 0.1 mm^2):

| Part | Same file on leader and follower? |
| --- | --- |
| `Upper_arm_SO101` | **yes** (117 328 mm^3, 27 903 mm^2 in all three files) |
| `Under_arm_SO101` | **yes** (92 895 mm^3, 22 676 mm^2) |
| `Base_SO101`, `Base_motor_holder_SO101`, `Motor_holder_SO101_Base`, `Rotation_Pitch_SO101`, `Wrist_Roll_Pitch_SO101`, `WaveShare_Mounting_Plate_SO101` | yes |
| `Motor_holder_SO101_Wrist` | same part (same face count in both plates) |

So **the long links are identical for both arms**: `stl/long_arm/Upper_arm_SO101_plus140_spring.stl` and `Under_arm_SO101_plus150.stl` (the final 57 mm-study size, #31; print each file twice).

Leader-specific differences (SO-ARM100 README, "Leader-Specific Parts", and the LeRobot SO-101 docs):

- **Parts:** `Handle_SO101`, `Trigger_SO101`, `Wrist_Roll_SO101` replace the follower's `Moving_Jaw_SO101` and `Wrist_Roll_Follower_SO101`. They are stock and unchanged: reuse them from the existing leader (print oriented copies are in `stl/stock_oriented/` if one breaks: 3 h 08 m, 80 g on the X1C).
- **Servo gear ratios (leader, [LeRobot docs](https://huggingface.co/docs/lerobot/so101)):** shoulder_pan 1/191, shoulder_lift 1/345, elbow_flex 1/191, wrist_flex 1/147, wrist_roll 1/147, gripper 1/147. Bundle: 3 x C046 (1/147), 2 x C044 (1/191), 1 x C001 (1/345). The follower is all 1/345. With all-12 V servos the leader is also high-ratio at every joint (the official leader deliberately mixes lower ratios so it is easy to move).
- **Voltage:** upstream says "the leader arm is always 7.4V for the SO101", but the user's leader servos are 12 V (assumption above), so the leader bus runs at **12 V** on its own Waveshare adapter and its own 12 V, 5 A+ supply (`BOM.md`, "12 V buses").
- **No extra screws or horns:** same joints, same fasteners.

## Gravity on the long leader: a shoulder spring is needed (supersedes the earlier "droop is a non-issue")

The leader runs with **torque off** during teleoperation, so its servos hold the pose only by gear friction. The LeRobot docs say the official leader uses mixed gear ratios "to make sure it can both sustain its own weight and it can be moved without requiring much force."
The long links add a lot of gravity torque. Static torque with torque off, no payload, worst case (upper arm and forearm both horizontal):

| | shoulder_lift | elbow_flex | wrist_flex |
| --- | --- | --- | --- |
| stock leader (arm agent / mine) | 0.85 / 0.97 N*m | 0.45 / 0.52 N*m | 0.12 / 0.16 N*m |
| Extended +50 (arm agent / mine) | 1.22 / 1.35 N*m | 0.58 / 0.67 N*m | 0.12 / 0.16 N*m |
| **long +140/+150 (arm agent / mine)** | **1.91 / 2.21 N*m** | **0.85 / 0.99 N*m** | 0.12 / 0.16 N*m |

The first number in each pair is the 57 mm study's (#31, PR #44, +-10%); the second is my point-mass estimate with assumed masses (`tools/leader_droop.py`). They agree within about 8%.
At the final length the leader shoulder carries about **2.3 times the stock leader's load**. The unpowered holding torque of an STS3215 by gear friction is not published, so we cannot promise gear friction alone holds it.

**Decision from #31: both arms get a shoulder gravity spring**, the same part and geometry on the leader: an extension spring (0.306 N/mm, 70 mm free length, rated for 40 N and 180 mm) from the base hook (110 mm behind, 40 mm above the lift axis, on the printed shoulder bracket) to the arm hook (58 mm along the upper arm, 25 mm behind its centreline, on the printed ear). The leader shoulder peak drops from 1.91 to 0.77 N*m (arm agent). Printed anchors and shopping list: `README.md`. Leader gears: **1/345 on shoulder and elbow** (#31); with the user's 12 V servos assumed on the leader (assumption above) every joint is already high ratio.

The **stiffness** trade-off remains: high-ratio joints are hard to back-drive, and a spring changes the feel too (it offsets the weight, which usually helps). Check it as below.

### Stiffness check (feel test, torque-off backdrive force)

1. Power the leader on 12 V with torque off (as in teleop). Hold the handle and move each joint slowly through its range. Note which joints feel stiff or notchy.
2. Optional number: hang a luggage/fishing scale or a small known weight (for example a 200 g bottle) on a string at the handle, with the arm folded to the READY pose. Note the force needed to start each joint moving from rest (a "backdrive force"). We have no pass/fail value from upstream; compare it with how the follower feels to teleoperate, and with the official leader if one is at hand. If you cannot comfortably do slow 10 mm moves at the handle, treat it as too stiff.
3. Repeat for the wrist joints and the gripper trigger, which should be the lightest.

### If it is too stiff (mitigation)

- **Swap the stiffest leader joints to the official lower-ratio 7.4 V leader servos** (C046 1/147 for wrist_flex, wrist_roll and gripper, C044 1/191 for shoulder_pan and elbow_flex; the official shoulder_lift stays 1/345). Those are 7.4 V parts, so they **cannot share a bus with 12 V servos**: they need a **separate 7.4 V bus** with its own Waveshare adapter and 5 V supply (what the stock leader used), i.e. an all-7.4 V leader. Mixing a few 7.4 V servos into the 12 V leader bus is not possible (a 12 V bus would damage them). Cost: about $13.89 each on Alibaba per the SO-ARM100 BOM.
- The long links are the same files, and the stock leader's calibration approach is unchanged; recalibrate after a swap.
- Cheaper first step: check that no cable pulls and that the horn screws are not over-tight (friction that does not come from the gears is the easiest stiffness to remove).

### Other droop mitigations (if the spring alone does not hold the stretched pose)

1. **Friction or a small counterweight** on the shoulder (a 30-60 g weight on a short arm behind the shoulder). Needs a place to mount it; not designed here.
2. **Hold it by hand:** during teleop the operator is gripping the handle anyway.
3. **Software (not in LeRobot):** a small holding torque (gravity compensation) would need a code change and makes the leader harder to move; not recommended.

### Droop test (do it once the leader is assembled, calibrated and the spring is fitted)

1. Power the leader (torque off, as in teleop). Extend it horizontally by hand, let go, and watch for 10 s.
2. **Pass:** it stays put or drifts less than a few degrees. **Fail:** any joint sinks to the stop.
3. Repeat at 45 degrees up and in the folded READY pose (from the repo README): it must hold there.
4. Record which joint sank first (if any). Expect the spring to be what holds the shoulder; adjust its preload until the stretched pose stays put.

## Leader cables

Same issue as the follower: each link is 125 mm longer, so the cable run along each link needs about **+300 mm** on the elbow and wrist-flex cables vs stock (#31's figure; we could not verify the lengths in the stock kit, so measure after dry-fitting). Buy the same quantity as for the follower (see `BOM.md`).

## Leader assembly and calibration

1. Swap the leader's upper arm and forearm for the second pair of long links; keep its servos, horns, handle, trigger, and board.
2. Keep the servo IDs 1-6 (gears: the user's 12 V servos, see the assumption above). For a fresh servo: `lerobot-setup-motors --teleop.type=so101_leader --teleop.port=/dev/ttyACM1`, one servo at a time.
3. Calibrate (middle pose, then sweep every joint, as in the [LeRobot docs](https://huggingface.co/docs/lerobot/so101)):
   `source setup/env.sh; lerobot-calibrate --teleop.type=so101_leader --teleop.port=/dev/ttyACM1 --teleop.id=leader`
   Hold the **same middle pose** you used for the follower (the repo README warns that mismatched poses break the joint mapping).
4. Commit `calib/lerobot/` (teleoperators/so_leader/leader.json).
5. Teleop check: move each leader joint slowly and confirm the follower matches in joint space (same angles), including the gripper trigger.
6. `src/robot/joint_bridge.py` converts joint units for the checkpoint; the leader's longer links do not change it, since it works on joint angles.

## Print plan: both arms

The long parts are 281-282 mm, so each needs its own plate (one part per print, diagonal on the X1C bed; neither fits the MK3S+). Print **one link first** and check it; the leader uses the same plates again:

| Session | Plates (`slicer/bambu_x1c/`) | X1C time | Filament |
| --- | --- | --- | --- |
| 1 (follower) | `0_fit_gauges`, `1_upper_arm_plus140` | 24 m + 5 h 07 m | 149 g |
| 2 (follower) | `1_forearm_plus150`, `1_shoulder_bracket_springpost` (+ `2_wrist_camera_mount`) | 3 h 27 m + 3 h 28 m (+ 31 m) | 183 g (+14 g) |
| 3-4 (leader) | `1_upper_arm_plus140`; `1_forearm_plus150`, `1_shoulder_bracket_springpost` again | 5 h 07 m; 6 h 55 m | 135 g; 183 g |

Both arms: about 24 h 04 m and 636 g of PLA on the X1C for the must-print list, plus the gauges and the wrist mount. Do the fit gauge only once.
