# Simul-rail renders (design visualisation, issue #202, PR #213)

**Rendered design visualisations, not real footage.** Nothing shown here was built. Scripts: `tools/simul_render/` (see its `README_render.txt`).
Videos are not in git (Drive / YouTube). The stills below are small JPEG excerpts.

| file | what |
|---|---|
| `R_take_wide_frame.jpg`, `R_take_follow_cam_frame.jpg`, `R_take_gripper_closeup_frame.jpg` | frames from the real-time (1x) multi-camera R take: white printed SO-101 with black servos, real planner moves |
| `R_clamps.jpg`, `R_drag_chain_bend.jpg` | R: C-clamp on the strut at the table edge; plan-view drag-chain U-bend on the off-table trough (arm colour in older stills is the superseded coral, none visible here) |
| `lean_Bwood_*.jpg` | lean B-wood plan (plywood top on a 2x4 frame, two 2040 V-slot beams, V-wheel carriage, STS3215 + 60T pulley, 8 different boards). Plan, wheels untested |

Honest limits: moves needing a mid-move carriage hop (B / B-wood) are not planned yet (#220); drag chain links, cable loop and belt details are schematic where the design JSON gives no detail; the first R take skipped board 1 because of a tray-placement scene bug (#241), the second includes it.
