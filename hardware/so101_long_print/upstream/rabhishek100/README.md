# SO-101 Extended & 6-DoF Variants

This repository collects the mechanical assets and LeRobot plugins for two custom takes on the SO-101 robotic arm:

- **Extended SO-101** - the upper arm and forearm links are each lengthened by 50 mm, increasing reach without altering electronics or firmware.
- **SO-101 with elbow rotation (6-DoF)** - adds a powered elbow roll joint so the follower can uncouple forearm rotation from the wrist.

[Watch both arms in action](https://www.youtube.com/shorts/mU7XFnt7k8Q).

| Extended links | Added elbow rotation |
| --- | --- |
| ![Extended SO-101 assembly](stl_files/so101_extended/S101_extended_assembled_mod.png) | ![6-DoF SO-101 assembly](stl_files/so101_6dof/SO101_dof6_assembled_mod.png) |

---

## Repository Layout
- `stl_files/so101_extended` - printable parts and renders for the 50 mm link extension.
- `stl_files/so101_6dof` - printable parts and renders for the elbow-roll upgrade.
- `lerobot_robot_so101e` - LeRobot robot plugin that exposes the follower-side 6-DoF arm (`so101e_follower`).
- `lerobot_robot_so101e/lerobot_teleoperator_so101e_leader` - matching teleoperator plugin (`so101e_leader`) for bilateral setups.

---

## Mechanical Variants

### Extended SO-101 (no firmware changes)
- The upper-arm and forearm modules are stretched by 50 mm each; all joint housings, belts, and motors remain stock.
- Printable assets:
  - `stl_files/so101_extended/SO101_extended_links_mod.stl` - revised link bodies.
  - `stl_files/so101_extended/S101_extended_assembled_mod.stl` - complete reference assembly.
- Use the stock SO-101 build guide and hardware list. The longer links require belts to be re-tensioned but reuse the original pulleys and idlers.
- Because there are no new joints or sensors, **no LeRobot code changes are required**. Continue to control the arm with the standard `so101_follower` and `so101_leader` configurations from upstream LeRobot.

### SO-101 with Elbow Rotation (adds 6th DoF)
- Introduces an additional Feetech servo between the upper arm and forearm, enabling forearm roll without disturbing the shoulder.
- Printable assets:
  - `stl_files/so101_6dof/SO101_dof6_modified_links_mod.stl` - link updates that accept the extra servo.
  - `stl_files/so101_6dof/SO101_dof6_assembled_mod.stl` - complete reference assembly.
- Requires wiring the new servo onto the existing RS485 bus and assigning it Feetech ID `7` (default mapping below).
- This hardware **does** need new software: install the plugins shipped in `lerobot_robot_so101e` to unlock the extra joint in LeRobot.

---

## LeRobot Integration

### Installation
Install the plugins in editable mode (easier while iterating on calibration files):

```bash
pip install -e lerobot_robot_so101e
pip install -e lerobot_robot_so101e/lerobot_teleoperator_so101e_leader
```

Each package follows LeRobot's Bring-Your-Own-Hardware naming conventions, so the CLI will auto-discover `so101e_follower` and `so101e_leader` once installed.

### Default Joint Mapping

| Joint | Motor ID | Notes |
| --- | --- | --- |
| `shoulder_pan` | 1 | Base yaw |
| `shoulder_lift` | 2 | Shoulder pitch |
| `elbow_flex` | 3 | Elbow pitch |
| `wrist_flex` | 4 | Wrist pitch |
| `wrist_roll` | 5 | Wrist roll |
| `gripper` | 6 | Uses `MotorNormMode.RANGE_0_100` |
| `elbow_rotate` | 7 | New servo that adds the 6th DoF |

Adjust IDs in `so101e_follower.py` / `so101e_leader.py` if your wiring differs.

### Running the follower and teleoperator

```bash
# Follower arm with elbow rotation
lerobot-record \
  --robot.type=so101e_follower \
  --robot.port=/dev/ttyUSB0 \
  --robot.use_degrees=false

# Optional leader arm for motion mirroring
lerobot-teleoperate \
  --teleop.type=so101e_leader \
  --teleop.port=/dev/ttyUSB1
```

Both binaries support `--robot.cameras.*` / `--teleop.*` overrides if you add USB or CSI cameras to the setup. See the module docstrings for additional parameters.

### Calibration Workflow
- First connection prompts you to reuse an existing calibration file or walk through the interactive calibration routine.
- The routine stores homing offsets and travel limits for each motor; results are saved under the usual LeRobot calibration directory so they can be reused.
- To reassign motor IDs on a fresh bus, instantiate `SO101EFollower` from a short Python script and call `setup_motors()`; the helper walks you through plugging in one servo at a time.

---

## Working With The Extended Hardware
- After printing the longer links, re-run mechanical calibration to ensure the arm still zeros in a neutral pose - no firmware updates required.
- Because link lengths change, update any kinematic parameters in downstream planners or task scripts (e.g., URDF, DH table) to reflect the +50 mm offsets per link.
- Control remains identical to the original SO-101: retain the upstream LeRobot `so101_follower` / `so101_leader` configs or any custom wrappers you already use.

---

## Development Tips
- The `_legacy.py` shims included in each plugin patch older LeRobot versions that lack BYOH entrypoint discovery - import the module once at startup if you are pinned to an older release.
- Unit tests are not bundled; rely on LeRobot's existing simulation or dry-run tooling to validate trajectories before running on hardware.
- Open-source license: see `LICENSE`.

For questions or contributions, open an issue or PR on this repository. Happy building!
