# LeRobot calibrations (committed: the team shares one robot)

`setup/env.sh` points `HF_LEROBOT_CALIBRATION` here. Expected files after calibrating (README section 4a):

| file | arm | id |
|---|---|---|
| `robots/so_follower/so101_long_follower.json` | the LONG follower (+140/+150 mm) | **`so101_long_follower`** (any id containing "long" is treated as long) |
| `teleoperators/so_leader/leader.json` | the STOCK leader | `leader` |

Calibrate the long follower with its shoulder_lift swept ONLY down to the spring post and never edit these JSON files by hand (`range_min` of shoulder_lift is the servo's position limit at the post).
Teleoperate and record the long follower only with `src/robot/arms/leader_stock/teleop_long.py` / `record_long.py`, never `lerobot-teleoperate` / `lerobot-record`: see `docs/LEADER_STOCK.md`.
