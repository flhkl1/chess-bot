# The extended leader arm (REQUIRED)

Any change to the follower's geometry needs the same change on the leader, because LeRobot teleoperation copies **joint angles**, not tool positions
(user, 2026-11-18). So the extended leader is **required**, not optional: print the two extended links a second time.

## Verified against the official files (SO-ARM100 `a758567`, 2026-11-18)

I split `STL/SO101/Leader/Prusa_Leader_SO101.stl` and `STL/SO101/Follower/Prusa_Follower_SO101.stl` into their bodies and compared them with the
individual part STLs by volume and surface area (`tools/` scripts; to 0.1 mm^3 and 0.1 mm^2):

| Part | Same file on leader and follower? |
| --- | --- |
| `Upper_arm_SO101` | **yes** (117 328 mm^3, 27 903 mm^2 in all three files) |
| `Under_arm_SO101` | **yes** (92 895 mm^3, 22 676 mm^2) |
| `Base_SO101`, `Base_motor_holder_SO101`, `Motor_holder_SO101_Base`, `Rotation_Pitch_SO101`, `Wrist_Roll_Pitch_SO101`, `WaveShare_Mounting_Plate_SO101` | yes |
| `Motor_holder_SO101_Wrist` | same part (same face count in both plates) |

So **the extended links from rabhishek100 are identical for both arms**: `stl/new_extended/Upper_arm_SO101_extended.stl` and `Under_arm_SO101_extended.stl`.

Leader-specific differences (SO-ARM100 README, "Leader-Specific Parts", and the LeRobot SO-101 docs):

- **Parts:** `Handle_SO101`, `Trigger_SO101`, `Wrist_Roll_SO101` replace the follower's `Moving_Jaw_SO101` and `Wrist_Roll_Follower_SO101`. They are stock and unchanged: reuse them from the existing leader (print oriented copies are in `stl/stock_oriented/` if one breaks: 3 h 08 m, 80 g on the X1C).
- **Servo gear ratios (leader, [LeRobot docs](https://huggingface.co/docs/lerobot/so101)):** shoulder_pan 1/191, shoulder_lift 1/345, elbow_flex 1/191, wrist_flex 1/147, wrist_roll 1/147, gripper 1/147. Bundle: 3 x C046 (1/147), 2 x C044 (1/191), 1 x C001 (1/345). The follower is all 1/345.
- **Voltage:** upstream says "the leader arm is always 7.4V for the SO101". Keep the leader's own board and supply as they are (see "12 V servos" in `BOM.md`).
- **No extra screws or horns:** same joints, same fasteners.

## Will a longer leader droop?

The leader runs with **torque off** during teleoperation, so its servos hold the pose only by gear friction; the LeRobot docs say the mixed gear ratios are chosen "to make sure it can both sustain its own weight and it can be moved without requiring much force."
Longer links mean more gravity torque. A point-mass estimate with **assumed** masses (`tools/leader_droop.py`, fully stretched horizontally, the worst case):

| | shoulder_lift | elbow_flex | wrist_flex |
| --- | --- | --- | --- |
| stock leader | 0.97 N*m | 0.52 N*m | 0.16 N*m |
| extended leader | **1.33 N*m** | **0.67 N*m** | 0.16 N*m |
| ratio | **x1.38** | **x1.29** | x1.0 |

We do not know the unpowered holding torque of an STS3215, so we cannot say whether the stock leader has margin. Read it as: the **shoulder_lift and elbow_flex** joints carry about 30-40% more load than the stock leader they were designed around, and wrist joints carry the same.
Teleoperating chess happens mostly folded in near the base, where the gravity arm is short, so droop is most likely in the stretched pose. **It must be tested after assembly** (test below). Mitigations, cheapest first (all untested by us):

1. **Do nothing and test.** The extended links are only a bit heavier; it may hold.
2. **Friction:** a thin shim or a small piece of rubber/foam in the joint stack (between the link and the servo horn bearing surface) adds drag without a motor. Do not over-tighten the horn screws: calibration reads the encoder, so extra friction is safe for the data but makes the leader stiff.
3. **Swap the leader's elbow servo from 1/191 (C044) to 1/345 (C001):** a higher ratio holds more by friction at the cost of a stiffer feel. Buy 1-2 spare C001 (about $14 each, `BOM.md`). Same ID and calibration procedure.
4. **Counterweight or spring** on the shoulder: a rubber band or small torsion/gas spring from the base to the upper arm, or a 30-60 g weight on a short arm behind the shoulder. Needs a place to mount it; not designed here.
5. **Hold it by hand or rest it:** during teleop the operator is gripping the handle anyway.
6. **Software (not in LeRobot):** give the leader a small holding torque (gravity compensation). Would need a code change and the leader on 7.4 V with torque enabled, which makes it harder to move; not recommended unless 1-4 fail.

### Droop test (do it once the leader is assembled and calibrated)

1. Power the leader (torque off, as in teleop). Extend it horizontally by hand, let go, and watch for 10 s.
2. **Pass:** it stays put or drifts less than a few degrees. **Fail:** any joint sinks to the stop.
3. Repeat at 45 degrees up and in the folded READY pose (from the repo README): it must hold there.
4. Record which joint sank first; that decides the mitigation (usually elbow_flex).

## Leader cables

Same issue as the follower: each link is 50 mm longer, so the cable run along each link needs about **+100 mm** on the elbow and wrist-flex cables (#31's figure; we could not verify the lengths in the stock kit, so measure after dry-fitting). Buy the same quantity as for the follower (see `BOM.md`).

## Leader assembly and calibration

1. Swap the leader's upper arm and forearm for the second pair of extended links; keep its servos, horns, handle, trigger, and board.
2. Keep the servo IDs 1-6 and gears as above. For a fresh servo: `lerobot-setup-motors --teleop.type=so101_leader --teleop.port=/dev/ttyACM1`, one servo at a time.
3. Calibrate (middle pose, then sweep every joint, as in the [LeRobot docs](https://huggingface.co/docs/lerobot/so101)):
   `source setup/env.sh; lerobot-calibrate --teleop.type=so101_leader --teleop.port=/dev/ttyACM1 --teleop.id=leader`
   Hold the **same middle pose** you used for the follower (the repo README warns that mismatched poses break the joint mapping).
4. Commit `calib/lerobot/` (teleoperators/so_leader/leader.json).
5. Teleop check: move each leader joint slowly and confirm the follower matches in joint space (same angles), including the gripper trigger.
6. `src/robot/joint_bridge.py` converts joint units for the checkpoint; the leader's longer links do not change it, since it works on joint angles.

## Print plan: both arms in two sessions

Four links do not fit on one plate (a 256 mm X1C bed fits only two of these 192 x 67 mm parts side by side), so print two plates, one per arm. The two plate files are identical copies of the same two-link plate, named for the arm:

| Session | Plate | X1C time | Filament |
| --- | --- | --- | --- |
| 1 | `0_fit_gauges` + `1a_follower_links` (+ `2_wrist_camera_mount`) | 23 m + 5 h 31 m (+ 31 m) | 169 g (+14 g) |
| 2 | `1b_leader_links` | 5 h 31 m | 155 g |

Both arms: about 11 h 20 m and 324 g of PLA on the X1C for the must-print list (2 gauges + 4 links), about 11 h 50 m and 338 g with the wrist mount. Do the fit gauge only once, in session 1, and reuse the same settings in session 2.
