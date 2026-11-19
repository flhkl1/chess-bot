# The leader arm stays STOCK

**User decision (2026-11-18): the leader arm stays stock** (no long links, no shoulder spring, stock clamping), and printing is for the **follower only**. LeRobot teleoperation maps joint angles 1:1 between leader and follower, as ALOHA and GELLO do with leaders of a different size from the follower. The evidence (cited papers and a simulation demo) is in [`docs/LEADER_STOCK.md`](../../docs/LEADER_STOCK.md); that file is written by the evidence agent and exists once its PR is merged.

What this means for the kit:
- **Nothing to print for the leader.** The long links, the shoulder bracket with the spring strut and the spring are follower parts (quantity 1 each). The leader keeps its stock upper arm, forearm, shoulder bracket, handle, trigger and servos.
- **Servos and power:** the leader keeps its stock servo set (the official leader's mixed 1/147, 1/191 and 1/345 7.4 V servos, or whatever the team already has) on its own Waveshare board and 5 V supply, as before; the 12 V servos and the 12 V 5 A supply are for the follower only. Never put 12 V on the leader's bus.
- **Calibration:** unchanged: `lerobot-calibrate --teleop.type=so101_leader --teleop.port=... --teleop.id=leader`, holding the same middle pose as for the follower (our README, section 4a). The follower's long links change the follower's reach, not the joint mapping, so the checkpoints and recorded demos use joint angles as before; see `docs/LEADER_STOCK.md` for the 1:1 mapping argument.
- **Leader hand loads and the leader's base are no longer part of this kit's design:** the leader's own mounting stays the stock clamping (the base hold-down spec of this kit is for the follower's plate).

## Archived: the long-leader work (not used)

Earlier in the project the leader was designed with the same long links (issue #67): identical links verified against the official leader plate, a gravity analysis (leader shoulder torque about 1.9-2.2 N*m at full stretch against 0.85-0.97 N*m stock), spring and droop mitigations, and upright print orientations for the yoke pieces after the structural FE found layer-adhesion failures at a 20 N hand force. The files are kept in `stl/candidates/leader_long_not_used/` (see its `NOTE.md`) in case the decision changes; nothing there is in the print list, the totals, or the shopping list.
