# Knocked-over and displaced piece recovery (planned subproject)

**Status: planned, skeleton only.** Issue [#83](https://github.com/flhkl1/chess-bot/issues/83). Back to the [project README](../../README.md#subprojects).

## Why

When the robot or a person knocks a piece over or off its square, the robot has to put the position back on its own time
and then carry on. That is FIDE Laws of Chess Art. 7.4. The verbatim text of 7.4 and of the handling rules that still
apply while restoring (4.1 one hand, 4.2 adjusting, 4.3 touch-move) is quoted in `docs/FIDE_COMPLIANCE.md` (issue
[#81](https://github.com/flhkl1/chess-bot/issues/81)). Today the IK player ([#28](https://github.com/flhkl1/chess-bot/issues/28))
only detects and logs a displaced piece, then pauses and announces it.

## The cases, easiest first

| Case | What happened | Likely method |
|---|---|---|
| A | piece still upright, shifted on or next to its square | normal IK pick and place; the wrist-camera adjust in the IK player already does most of this |
| B | piece toppled, lying on the board | needs the lying pose (position, axis direction, which end is the head), a side grasp, and a stand-up motion (regrasp, or tip it up), then the normal place |
| C | piece toppled and rolled far away, or off the board | may be out of reach or hidden; find it, try B if reachable, otherwise announce and ask the human |
| D | several pieces displaced at once | also needs which piece came from which square, from the last known position (move tracker and rules layer) |

## Approaches to compare

1. **Classical: perception plus IK.**
   - Detect toppled pieces in the overhead and wrist views.
   - Estimate the lying pose: segment the piece and fit its axis on the board plane, or fit the piece mesh.
   - Plan a side grasp at the waist, lift, roll the wrist 90 degrees to stand the piece up, set it down, regrasp from
     above and place it on its square.
   - Everything runs in the existing MuJoCo sim and planner.
2. **Learned: VLA.**
   - Demonstrations come from teleoperation with the stock leader arm (see `docs/LEADER_STOCK.md`) or from a scripted
     expert in the sim.
   - Fine-tune pi0.5 on Colab, with the task given in language ("stand the knocked-over bishop back on c4").
   - The user's hunch: estimating the pose of a toppled piece that may be far away could be easier for a learned policy
     than for hand-written perception.
3. **Hybrid.** Classical perception says which piece and where, and a short learned skill does the stand-up.

## What exists to build on

- **IK player and MuJoCo sim** with real piece meshes, the wrist-camera refinement and torque-limited smooth motion
  (`ik_chess/` on `ik-chess`, PR #33). Adding a random knock perturbation gives the test bed.
- **Displaced-piece detection inputs.** The overhead piece reader and rules layer (#7) give the expected position. The
  wrist-camera probe (#21) gives a close look at uncertain squares.
- **Learning pipeline.** pi0.5 pipeline and Colab notebooks (#39, PR #40), and a backbone study for robust perception
  (#58).
- **FIDE arbiter** (#81): it logs displaced-piece events and can check that only the displaced pieces were touched.

## Proposed plan

| Step | Deliverable |
|---|---|
| M0 | sim test bed: scripted knock generator for cases A-D, success and timing metrics |
| M1 | detection: displaced and toppled piece detector from the post-move views, with precision and recall |
| M2 | case A (mostly there) and case B with the classical stand-up in sim |
| M3 | learned alternative for B and C, compared with M2 |
| M4 | real robot, with the stock leader for demonstrations |

## Metrics

- detection recall and precision;
- restore success rate and time;
- no new displacements while restoring;
- FIDE handling: done on the robot's own time, touching only the displaced pieces.

## Open questions

- Can the two-finger SO-101 gripper hold a lying king, given its opening and the piece width, and stand it up without dropping it?
- Is one overhead view enough for the lying pose, or does the wrist camera need a close look?
- Is a VLA needed for case B, or only for C?
