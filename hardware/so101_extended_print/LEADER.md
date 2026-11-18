# The extended leader arm (REQUIRED)

Any change to the follower's geometry needs the same change on the leader, because LeRobot teleoperation copies **joint angles**, not tool positions
(user, 2026-11-18). So the extended leader is **required**, not optional: print the two extended links a second time.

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

So **the extended links from rabhishek100 are identical for both arms**: `stl/new_extended/Upper_arm_SO101_extended.stl` and `Under_arm_SO101_extended.stl`.

Leader-specific differences (SO-ARM100 README, "Leader-Specific Parts", and the LeRobot SO-101 docs):

- **Parts:** `Handle_SO101`, `Trigger_SO101`, `Wrist_Roll_SO101` replace the follower's `Moving_Jaw_SO101` and `Wrist_Roll_Follower_SO101`. They are stock and unchanged: reuse them from the existing leader (print oriented copies are in `stl/stock_oriented/` if one breaks: 3 h 08 m, 80 g on the X1C).
- **Servo gear ratios (leader, [LeRobot docs](https://huggingface.co/docs/lerobot/so101)):** shoulder_pan 1/191, shoulder_lift 1/345, elbow_flex 1/191, wrist_flex 1/147, wrist_roll 1/147, gripper 1/147. Bundle: 3 x C046 (1/147), 2 x C044 (1/191), 1 x C001 (1/345). The follower is all 1/345. With all-12 V servos the leader is also high-ratio at every joint (the official leader deliberately mixes lower ratios so it is easy to move).
- **Voltage:** upstream says "the leader arm is always 7.4V for the SO101", but the user's leader servos are 12 V (assumption above), so the leader bus runs at **12 V** on its own Waveshare adapter and its own 12 V, 5 A+ supply (`BOM.md`, "12 V buses").
- **No extra screws or horns:** same joints, same fasteners.

## Will a longer leader droop? (now low-risk) and is it too stiff? (new risk)

The leader runs with **torque off** during teleoperation, so its servos hold the pose only by gear friction. The LeRobot docs say the official leader uses mixed gear ratios "to make sure it can both sustain its own weight and it can be moved without requiring much force."
A point-mass estimate with **assumed** masses (`tools/leader_droop.py`, fully stretched horizontally, the worst case) says the extended links add gravity load:

| | shoulder_lift | elbow_flex | wrist_flex |
| --- | --- | --- | --- |
| stock leader | 0.97 N*m | 0.52 N*m | 0.16 N*m |
| extended leader | 1.33 N*m | 0.67 N*m | 0.16 N*m |
| ratio | x1.38 | x1.29 | x1.0 |

**With 12 V high-ratio servos on every leader joint, droop should be a non-issue.** The high gear ratio holds the arm by friction (the official leader already uses the highest ratio, 1/345, on the shoulder_lift that carries the most load, and only the elbow and wrist were lower), and the extended leader's added load is 30-40% at two joints. This is an expectation from the gear ratios, not something we measured, so the droop test below stays, marked **low-risk**.

**The trade-off is stiffness.** A high-ratio servo with torque off is hard to back-drive, and all-1/345 joints are stiffer than the official leader's 1/147 wrist and 1/191 elbow. In teleoperation a stiff leader feels heavy, tires the operator, and makes small precise motions (chess pieces) harder. **That, not droop, is the risk to check.**

### Stiffness check (feel test, torque-off backdrive force)

1. Power the leader on 12 V with torque off (as in teleop). Hold the handle and move each joint slowly through its range. Note which joints feel stiff or notchy.
2. Optional number: hang a luggage/fishing scale or a small known weight (for example a 200 g bottle) on a string at the handle, with the arm folded to the READY pose. Note the force needed to start each joint moving from rest (a "backdrive force"). We have no pass/fail value from upstream; compare it with how the follower feels to teleoperate, and with the official leader if one is at hand. If you cannot comfortably do slow 10 mm moves at the handle, treat it as too stiff.
3. Repeat for the wrist joints and the gripper trigger, which should be the lightest.

### If it is too stiff (mitigation)

- **Swap the stiffest leader joints to the official lower-ratio 7.4 V leader servos** (C046 1/147 for wrist_flex, wrist_roll and gripper, C044 1/191 for shoulder_pan and elbow_flex; the official shoulder_lift stays 1/345). Those are 7.4 V parts, so they **cannot share a bus with 12 V servos**: they need a **separate 7.4 V bus** with its own Waveshare adapter and 5 V supply (what the stock leader used), i.e. an all-7.4 V leader. Mixing a few 7.4 V servos into the 12 V leader bus is not possible (a 12 V bus would damage them). Cost: about $13.89 each on Alibaba per the SO-ARM100 BOM.
- The extended links are still the same files, and the stock leader's calibration approach is unchanged; recalibrate after a swap.
- Cheaper first step: check that no cable pulls and that the horn screws are not over-tight (friction that does not come from the gears is the easiest stiffness to remove).

### Droop mitigations (only if the droop test fails; unlikely with 12 V high-ratio servos)

1. **Friction or a small counterweight/spring** on the shoulder: a rubber band or small spring from the base to the upper arm, or a 30-60 g weight on a short arm behind the shoulder. Needs a place to mount it; not designed here.
2. **Hold it by hand:** during teleop the operator is gripping the handle anyway.
3. **Software (not in LeRobot):** a small holding torque (gravity compensation) would need a code change and makes the leader harder to move; not recommended.

### Droop test (low-risk; do it once the leader is assembled and calibrated)

1. Power the leader (torque off, as in teleop). Extend it horizontally by hand, let go, and watch for 10 s.
2. **Pass:** it stays put or drifts less than a few degrees. **Fail:** any joint sinks to the stop.
3. Repeat at 45 degrees up and in the folded READY pose (from the repo README): it must hold there.
4. Record which joint sank first (if any). With 12 V high-ratio servos we expect none to; a sinking joint would be a surprise worth reporting.

## Leader cables

Same issue as the follower: each link is 50 mm longer, so the cable run along each link needs about **+100 mm** on the elbow and wrist-flex cables (#31's figure; we could not verify the lengths in the stock kit, so measure after dry-fitting). Buy the same quantity as for the follower (see `BOM.md`).

## Leader assembly and calibration

1. Swap the leader's upper arm and forearm for the second pair of extended links; keep its servos, horns, handle, trigger, and board.
2. Keep the servo IDs 1-6 (gears: the user's 12 V servos, see the assumption above). For a fresh servo: `lerobot-setup-motors --teleop.type=so101_leader --teleop.port=/dev/ttyACM1`, one servo at a time.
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
