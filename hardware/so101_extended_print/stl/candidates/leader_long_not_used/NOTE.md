# Leader with long links: NOT USED

**User decision (2026-11-18): the leader arm stays STOCK** (no long links, no spring, stock clamping). Teleoperation maps joint angles 1:1, as ALOHA and GELLO do with leaders of a different size; the evidence is in `docs/LEADER_STOCK.md` (written by the evidence agent; it exists once that PR is merged).

These files were made for a long leader (issue #67) and are kept only in case that decision changes:
- `Upper_arm_SO101_plus140_spring_split_B_yup.stl` and `Under_arm_SO101_plus150_split_A_yup.stl`: the shoulder-end and elbow-end pieces of the two-piece links, printed standing on their cheek faces so the hand load on the horn-screw holes lies in the layer plane (structural FE: flat prints fail at 20 N hand force; the upright forearm piece passes at 20 N, the upright upper-arm piece was never FE-checked).
- `slicer_bambu_x1c/`, `slicer_prusa_mk3s/`: the matching OrcaSlicer 3MFs (4 h 57 m and 3 h 19 m on the X1C).
Nothing here is in the print list, the totals or the shopping list.
