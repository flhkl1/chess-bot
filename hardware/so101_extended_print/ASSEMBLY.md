**Build it from the picture manual: [`manual/`](manual/) (LEGO-style, phone-friendly). This page is the reference appendix.**

# Assembly and bring-up (long arm, upper arm +140 mm and forearm +150 mm)

Follow the [official SO-101 assembly guide](https://github.com/TheRobotStudio/SO-ARM100) (SO-ARM100 README, "Assembly") and the [LeRobot SO-101 docs](https://huggingface.co/docs/lerobot/so101).
The **only physical difference** is that the old upper arm and forearm are replaced by the two longer printed links.

## Order of operations

1. **Print first** (see `PRINT_DAY.md`): fit gauges, then both links, then, optionally, the wrist-camera mount (optional spare only: the long arm reuses Jack's camera, bracket and calibration).
2. **Dry-fit one servo** in each pocket of the new links (the gauge test should have settled this). Clean support material out of pockets and holes.
3. **Power down and remove the cables** from the old upper arm and forearm. Keep the servos, horns and screws; write down which screw went where.
4. **Swap the upper arm** (shoulder-lift to elbow): move the elbow servo and its horn assembly onto the new 282 mm link exactly as on the old one.
5. **Swap the forearm** (elbow to wrist): same for the wrist-flex servo.
6. **Re-route the cables.** Check each 3-pin cable has slack through the whole range of motion (move each joint to both ends by hand, motors off). Swap in longer cables if any is tight.
7. **Wrist camera: reuse the existing wrist and gripper with Jack's camera and bracket; nothing changes and there is no recalibration** (hand-eye and housing model are in the gripper frame; `docs/PRINT_DAY_PROTOTYPE.md` 5b). After reassembly check that the USB cable reaches along the longer arm and take one snapshot to confirm the bracket did not shift. The steps below are only for the optional spare hex-nut mount: put the two M3 nuts in the hex recesses of the wrist-roll follower, remount the gripper servo, fit the mount with M3 x 8, attach the camera with 4 x M2 ([mount README](https://github.com/TheRobotStudio/SO-ARM100/tree/main/Optional/SO101_Wrist_Cam_Hex-Nut_Mount_32x32_UVC_Module)). Set 640x480 at 30 fps and focus by hand.
8. **Spring (follower, after the arm is assembled):** (a) with the arm resting leaning back (shoulder_lift about -45 deg, torque off) the spring is at its shortest; (b) check first that a 7.0 mm drill bit passes through both hooks of the 70 mm spring (README section 3); **STEEL PINS (2026-11-21, #136: the printed pins failed the creep target, so each anchor carries an M5 steel screw):** each anchor has a 5.3 mm through-hole along y (ream with a 5.5 mm bit if tight). **Head on the OUTER side, nut on the INNER face** (the outer stack must stay short: a long bolt tip hits the upper-arm plates at shoulder_lift -60 deg and below). Per anchor: push an ISO 7380 M5 button-head screw (shoulder bracket: **M5 x 40**, upper arm: **M5 x 25**; length arithmetic in BOM.md row "Spring pin hardware": under-head length = washer 1.2 + hook gap 2.4-4.6 + boss 27.0 (bracket) or 9.5 (upper arm) + washer 1.2 + thin nut 2.7 + at least one thread pitch 0.8 past the nut, so 35.3-37.5 mm for the bracket (M5 x 35 is too short) and 17.8-20.0 mm for the upper arm, where M5 x 20 has zero margin, so M5 x 25) with a **DIN 9021 washer (OD 15)** under its head through the hole **from the outside, inwards**, with the spring's open hook already on the shank between the printed collar and the washer (slide the bolt through the hook's loop (washer first); don't open or re-bend the hook); on the inner face put a second DIN 9021 washer and a **thin M5 nut (DIN 439)** with a drop of medium thread locker, snug (stop when the washers just bite: PLA creeps under the washers). **If the screw sticks out past the nut, cut it flush with the nut.** Do the shoulder bracket anchor first, then the upper arm anchor. Re-check both after the first hour of use and after 24 h. **HAND CHECK before any power:** fold the elbow, lean the arm back by hand with no force to shoulder_lift -55 deg, and look at the gap between the bracket anchor's outer stack and the upper-arm plates: **at least 2 mm passes; less than 2 mm: STOP, file the plate at the contact or print a relief on the upper arm (plate A / A2), and re-check.** The stack is also the hard stop when the arm falls back (spring post): expect a small dent in the PLA where it lands after a power-off drop; inspect it after T11 and T5. (d) move shoulder_lift by hand through -60..+60 deg: the spring must not touch the plate, the cables or the servo; (e) check with the arm vertical that the spring is just slightly stretched (the pull starts at 73.8 mm between the pin centres; with the arm vertical the centres are 87 mm apart, about 13 mm of stretch, about 4-5 N; a longer spring from the pack will be slack there, which is fine); (f) there is no preload to tune, the anchors are fixed; if the measured free length is longer than 70 mm, loop a non-stretch cord on the arm pin (cord = free length minus 70 mm) and hook the spring to the cord; if the arm still sags, measure the real spring and tell the arm agent. Set the software limit **shoulder_lift >= -55 deg** (#151/#152, steel anchor stack) on the follower and in the leader mapping (the base hook point is 7.4 mm from the plate at -60 deg and collides at -65 deg; do not tighten it, the nearest squares need -57.3 deg).
9. **Leader arm: nothing to do.** The leader stays stock (user decision, 2026-11-18): no long links, no spring, stock clamping; teleoperation maps joint angles 1:1 (`docs/LEADER_STOCK.md`). Calibrate it as before (`lerobot-calibrate --teleop.type=so101_leader ...`), holding the same middle pose as the follower.
10. **Base hold-down (PROVISIONAL until T11)**: stand the base on the table (cork-rubber mat under it, 1 mm foam strip on the ear tops), put one C-clamp with a printed shoe on each rear side ear, tighten each to about 80 kgf read on a bathroom scale, check the pan axis (centre of the base motor's shaft) is 80-100 mm (100 recommended; 75 mm fails a path-tracking check in sim, see #345) from the near edge of the squares, not the board frame, then run T11 (`docs/USER_CHECKLIST.md`). (**the stock base has NO mounting slots; the default hold-down is two C-clamps on its rear side ears with the printed shoes, PROVISIONAL until T11: `docs/ANTI_TIP.md`; the bolted plate is only the bench alternative**)

## Differences from stock

- Links 125 mm longer (upper arm 142.2 to 282.2 mm, forearm 130.7 to 280.7 mm; joint-to-joint 254 and 285 mm), follower only (57 mm study, #31; the leader stays stock).
- **Shoulder gravity spring on the follower** (one extension spring, spec 0.306 N/mm and 70 mm free length; the bought one MEASURED by the user 2026-12-02: 0.335 N/mm, 3.1 N initial tension, 70 mm empty, no set at 180 mm (about 40 N); rated for 40 N and 180 mm; spec, printed anchors, test and shopping list in `README.md`): peak static shoulder torque 2.23 to 1.09 N*m. The anchors are printed into the shoulder bracket and the upper arm: no hardware. The leader has no spring.
- **Base:** held down by two C-clamps on its rear side ears with two printed shoes, a cork-rubber mat under it (`docs/ANTI_TIP.md`); the 250 x 250 x 12 mm plywood plate bolted at its four corners to a fixed bench (drawing `drawings/base_plate.png`) is only the bench alternative; the base's own slots do not exist.
- **Cables:** elbow and wrist-flex cables at least the stock hop cable + 160 mm: see the [cable length rule](BOM.md#cable-length-rule) (the earlier +100 / +250 mm figures were for the +50 / +125 mm links).
- Longer cable runs.
- More torque on shoulder-lift and elbow (~65% of 7.4 V stall at the far squares per #31); the follower's servos are 12 V STS3215 (30 kg*cm; user, 2026-11-17, see `BOM.md`): see "12 V bus" in `BOM.md` (board accepts 9-12.6 V, one 12 V 5 A+ supply for the follower, never mix voltages on one bus, recalibrate after the swap).
- **No change** to servo IDs (1 shoulder_pan, 2 shoulder_lift, 3 elbow_flex, 4 wrist_flex, 5 wrist_roll, 6 gripper), wiring, gear ratios, or LeRobot code: keep `--robot.type=so101_follower`.
- Upstream's own wording: "re-run mechanical calibration to ensure the arm still zeros in a neutral pose" and "update any kinematic parameters in downstream planners (URDF)".

## Servo IDs and wiring

Unchanged. The existing servos already have IDs 1-6. If a servo is new, use `lerobot-setup-motors --robot.type=so101_follower --robot.port=/dev/ttyACM0` and connect one servo at a time.
Daisy-chain the bus exactly as the stock guide shows.

## Recalibrate (everything below changes because the geometry changed)

1. **LeRobot calibration** (our README section 4a): `source setup/env.sh; lerobot-calibrate --robot.type=so101_follower --robot.port=/dev/ttyACM0 --robot.id=so101_long_follower` (the long follower's id; sweep shoulder_lift only down to the spring post),
   hold the middle pose from the LeRobot docs, sweep each joint, then commit `calib/lerobot/`. Calibrate the (stock) leader the same way (`--teleop.type=so101_leader --teleop.id=leader`, same middle pose); see `LEADER.md`.
2. **Update the kinematic model**: the sim/IK/FK URDF (`src/robot/assets/so101.urdf`, used by `src/robot/wrist_cam.py`) must get +140 mm on the upper arm and +150 mm on the forearm
   (shoulder-lift to elbow joint offset) and on the forearm (elbow to wrist-flex joint offset). **The arm-choice agent (#31) generates the matching MJCF/URDF: `src/robot/arms/make_arm.py --preset long` (PR #44); use that, not a hand edit.**
3. **Camera lens calibration** (README 4b) is unaffected by the arm; re-run only if you moved the camera.
4. **Hand-eye / setup overlay** (README 4c, `src/robot/check_setup.py overhead|wrist`): rerun. The overhead overlay and the wrist FK both use the arm model, so they will be off until the URDF is updated.
5. **Touch test** (PLAN.md): touch the 4 board corners with the gripper tip and record the error in mm. Longer links amplify backlash, so expect a larger error than on the stock arm; this is the number that tells you whether the extended arm is worth it.
6. **The policy**: the shared checkpoint (Kripner's) was trained with a stock-length arm, and `src/robot/joint_bridge.py` only converts joint units, not link lengths. The same joint angles reach different places on a longer arm, so
   zero-shot use of that checkpoint on the long arm is not expected to work. **Decision for the user** (also raised in #31): fine-tune on real demos from the long arm, or use the scripted IK player (#28) with the new URDF.

## Software changes

- **Long arm: none** in LeRobot (upstream says so). The repo changes are the URDF/MJCF and anything that hard-codes link lengths.
- **6-DoF**: install the plugins in `upstream/rabhishek100/lerobot_robot_so101e` (from the upstream repo, `pip install -e`), use `--robot.type=so101e_follower`, add servo 7 to the bus.

## Post-assembly checklist

- [ ] Each joint moves through its full range by hand with motors off, with no cable pulling.
- [ ] All six servos answer on the bus (`lerobot-find-port`, then a calibration run reads all of them).
- [ ] **Base held down (PROVISIONAL until T11):** two C-clamps on the base's rear side ears with the two printed shoes, cork-rubber mat under the base, about 80 kgf per clamp read on a bathroom scale; the pull test T11 of `docs/USER_CHECKLIST.md` passed before the arm runs unattended (`docs/ANTI_TIP.md`). The 4-corner bolted plate is only the bench alternative.
- [ ] `lerobot-calibrate` finished and `calib/lerobot/` committed.
- [ ] URDF updated; `python src/robot/check_setup.py wrist` overlay lines up.
- [ ] Touch test on the 4 board corners: error in mm written down (PLAN.md metric).
- [ ] Servo temperature after 10 minutes of motion near full reach: warm, not hot to the touch.
- [ ] **Leader (stock):** calibrated with the same middle pose as the follower, and the follower mirrors it joint for joint in a teleop check done with `src/robot/arms/leader_stock/teleop_long.py` (`--dry-run`, `--check-only`, then live; NEVER `lerobot-teleoperate` / `lerobot-record` with the long arm) (`docs/LEADER_STOCK.md`).
- [ ] The follower on its own 12 V, 5 A+ supply and Waveshare Bus Servo Adapter (A) (`BOM.md`); no 5 V supply left connected to it. The leader keeps its stock board and 5 V supply.
- [ ] Shoulder gravity spring fitted on the follower; the follower holds READY and a stretched pose without the shoulder servo buzzing.
- [ ] First long link: servo fit checked and sag measured before the other three were printed.


### Structural verification checklist (from `docs/STRUCTURAL_VERIFICATION.md`, issue #53)

- [ ] (bench alternative only) base plate held down at its 4 corners; the default is the C-clamp hold-down above. Either way: pull the TCP with a 50 N scale up and sideways: no lift-off (T11).
- [ ] Pan axis at least `max(100 mm, border + 50 mm)` from the board edge.
- [ ] Spring ear printed with 6 perimeters and the root gusset; spring rate measured (DONE 2026-12-02: 0.335 N/mm, initial tension 3.1 N), never stretched beyond the lift hard stop (173 mm, 36 N with the measured spring).
- [ ] Horn screws tight; hang 1.5 kg at 0.2 m (2.94 N.m) for 10 min: no horn rotation, no cracks at the 4 holes.
- [ ] **Backlash measured per joint** (dial gauge at the TCP, section 9 of the structural doc, `backlash_analyze.py`); far-square RSS error below 5 mm or compensate in software.
- [ ] Splice (if the two-piece links are used): dowel holes reamed to zero slop (a loose 0.1 mm fit costs 1.9 mm at the TCP), M3 clamp bolts re-torqued after 1 h and 1 week.

## Two-piece links: splice assembly, dowel pins and re-torque (issues #60, #67)

For each split follower link (4 plates, 8 M3 x 20 screws, 8 nyloc nuts, 8 dowel pins of 3 mm):
1. Drop the 8 nyloc nuts into the hex pockets of the rail cores (from the bottom side, ring side toward the bottom plate) and lay the two bottom plates in their pockets.
2. Turn the link over, push the tenon of piece A into the mortise of piece B, lay the two top plates in their pockets (the counterbores face up).
3. Fit the 8 M3 x 20 screws from the top and tighten to firm (do not crush the PLA; the screws clamp the stack, they do not carry the shear).
4. **Ream the 8 dowel holes (printed 2.85 mm) to 3.0 mm through the whole stack (plate, core, plate) with a 3.0 mm drill bit turned by hand, then press the 8 steel dowel pins in** (a light tap is enough; if a pin is loose the hole was reamed oversize: use that hole for a drop of cyanoacrylate or move on to a spare pin). The dowels carry the shear in bearing on the PLA hole walls.
5. Check that the plates sit flush, that the link is straight against a ruler, and that nothing rocks.
6. **Re-torque:** re-tighten the 8 screws after the first hour under load (or after the first hour of teleoperation) and again after one week; PLA creeps under the clamp load, the nyloc nuts keep their grip and the dowels keep the alignment. Mark each screw head with a dot of paint so a turned screw is visible.

