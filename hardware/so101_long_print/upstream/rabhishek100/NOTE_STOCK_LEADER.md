# NOTE (ours, not part of the vendored upstream files)

The `so101e` LeRobot plugin in `lerobot_robot_so101e/` (and its `so101e_leader` teleoperator) assumes an EXTENDED LEADER arm. **We do not use that**: our leader stays STOCK and
only the follower is long (+140 mm upper arm, +150 mm forearm), decided 2026-11-18. So the `lerobot-teleoperate` and `lerobot-record` examples in this directory's README, and the
`so101e_*` plugin, do not apply to our setup, and plain `lerobot-teleoperate` / `lerobot-record` must never be used with our long follower either (the spring post cuts its shoulder range, so the stock
LeRobot chain drives that joint about 21 degrees off).

For real teleoperation and recording use `src/robot/arms/leader_stock/teleop_long.py` and `record_long.py` (follower id `so101_long_follower`), staged `--dry-run`, `--check-only`, then live with
`--i-am-at-the-robot`. See `docs/LEADER_STOCK.md` ("Teleop and calibration steps") in the repository root.
