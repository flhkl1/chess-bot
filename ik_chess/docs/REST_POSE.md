> **SUPERSEDED 2026-11-23 (user rule).** No arm rests sideways any more, anywhere. The resting pose of every arm is `arm.HOME_Q`: facing forward (pan 0), folded on its stops like the regular SO-101
> (stock: lift -99.8 deg, elbow +89.6, wrist at the model's range; long arm: pan 0 with the lift at its spring post, -57 deg, see `arm.LONG_REST_Q` and the evaluation in the section below), even where it hides the
> camera's view of the board. `world.park_q` and `world.home_q` are both that pose; the sideways imaging poses in `assets/imaging_poses.json` and the IK_HOME=center switch are no longer used by the simulator.
> The tent poses below are kept only as the record of the old study. `tests/test_rest_pose.py` fails if any arm's rest pose is sideways.

# Resting (parking) pose of the long SO-101 arms

Issue [#68](https://github.com/flhkl1/chess-bot/issues/68), PR #70. Data: `ik_chess/ik_chess/assets/imaging_poses.json` (read by `imaging.lookup` and `imaging.lookup_cooldown`),
comparison tables in `results/ik_chess/restpose/table.md`, renders and clip in `results/ik_chess/restpose/`.

## The poses (long arm +140/+150, joints pan, lift, elbow, wrist_flex in rad; roll 0, gripper 0.3)

Parking pose = an upright "tent" fold: pan at the side (|110 deg|), upper arm near vertical (lift +8..+24 deg), forearm folded back beside it (elbow +69..+87 deg), wrist flexed back (about -85 deg) so the gripper points at the table 14-40 mm above it. Robot 1 is the mirror of robot 0 (pan negated).

| layout (square / border / gap) | robot 0 | highest point | holding torque sum / worst joint (x stall) |
|---|---|---|---|
| 57 mm / 15 mm / 100 mm | [-1.920, 0.148, 1.504, -1.291] | see table.md | 0.20 / 0.06 |
| 57 mm / 25 mm / 100 mm | [-1.920, 0.419, 1.207, -1.553] | 0.373 m | 0.21 / 0.06 |
| 57 mm / 35 mm / 100 mm | [-1.920, 0.419, 1.207, -1.553] | 0.373 m | 0.21 / 0.06 |
| 57 mm / 51 mm / 113 mm (border ring may be hidden, see below) | [-1.920, 0.148, 1.504, -1.291] (robot 1 [1.920, 0.052, 1.521, -1.187]) | 0.39 m | 0.25 / 0.10 |
| 45 mm / 25 mm / 100 mm | [-1.920, 0.052, 1.521, -1.187] | 0.392 m | 0.16 / 0.05 |
| 45 mm / 51 mm / 113 mm | [-1.920, 0.314, 1.338, -1.449] | 0.382 m | 0.17 / 0.06 |

Old tower: 0.68 m high, 0.81 / 0.51 x stall, fell onto the other robot when limp. The first replacement (a stretched-out "crane") held 0.31 x stall continuously, which is why heat is now a heavily weighted cost (weights in `scripts/find_imaging_pose.py`: height 1/0.4 m, footprint 1/0.4 m, torque sum 4, worst joint 6, trip 0.25 per s, limp travel 0.6 per rad, TCP above 250 mm 4 per m).

## Hard constraints (all must hold, both robots parked; `ik_chess/restpose.py`, `scripts/find_imaging_pose.py`)

- 0 hidden board / border / piece-volume sample points in the overhead AND the diagonal camera (depth-tested, `imaging.BorderOcclusion`), at least 6 px between the arm and the board outline in the 960 px render.
- Joint limits (lift >= -57 deg as in the sim), no self-collision, arm at least 12 mm above the table, at least 30 mm from the board, pieces, clock, trays, the other robot and the camera stand (pole + lens, modelled in `restpose.py`), spring tendon at most 20 N.
- Power-loss safe: MuJoCo with actuators off, the shoulder spring tendon (0.302 N/mm, 70 mm free length), damping and joint friction at 0 and at the model value: nothing touched, at least 10 mm clear.
- The IK planner can leave and return: `Skills.leave_home` / `go_home` path (direct joint segment OR one of the arcs of `_mids`) is clear under the planner's own `Clearance`.

### 57 mm squares with a 51 mm border

With the overhead camera behind robot 0 the tent fold hides 37 of 18,777 sample points there, all of them in the OUTER BORDER RING (a 12 mm x 110 mm strip at the near-left board edge, x -0.279..-0.171 m, y 0.101..0.113 m); the playing area, the piece volume and the board outline stay fully visible (diagonal camera: 0 hidden). `find_imaging_pose.py --ring-ok` allows hidden points in that ring only (`imaging.BorderOcclusion(ring_ok=True)`) and was used for this layout alone. No relaxation of the squares was needed. The alternative that keeps the whole border visible is the camera rule below (move the lens to the side that keeps the fold clear).

## Cool-down pose (breaks and long idles)

For rest breaks the arm goes to its power-off equilibrium and the servos are switched OFF there: zero holding torque, zero servo heat. It may hide the board (nothing moves during a break). Shape: lift on its stop (commanded -0.995 rad, the stop is at -60 deg), elbow +79 deg, wrist +45 deg, about 0.30 m high, resting on the stop and on its own links; pan at the side (+-75..80 deg here, chosen as the pan nearest the equilibrium shape that clears every object and the planner). When the servos are cut the arm only sags 0.05-0.10 rad and nothing is touched (power-off sim, friction 0 and model value, at least 24 mm clear). If the servos stayed ON the same pose would still cost 0.30 x stall on the elbow, so use it with torque off.

| layout | robot 0 | robot 1 |
|---|---|---|
| 57 mm / 15 mm | [1.309, -0.995, 1.476, 0.682] | [-1.309, -0.995, 1.476, 0.682] |
| 57 mm / 25 mm | [1.309, -0.995, 1.376, 0.782] | [1.309, -0.995, 1.376, 0.782] |
| 57 mm / 35 mm | [-1.396, -0.995, 1.376, 0.782] | [-1.396, -0.995, 1.376, 0.782] |
| 45 mm / 25 mm | [1.309, -0.995, 1.376, 0.782] | [1.309, -0.995, 1.376, 0.782] |
| 45 mm / 51 mm | [1.396, -0.995, 1.376, 0.782] | [-1.396, -0.995, 1.376, 0.782] |
| 57 mm / 51 mm | [-1.396, -0.995, 1.376, 0.782] | [-1.396, -0.995, 1.376, 0.782] |

Stored as `cooldown` in the JSON, read with `imaging.lookup_cooldown(L, arm)`. The parking pose above is for the waiting time between moves (0.05-0.06 x stall per joint, about 1/5 of the old tower's heat), the cool-down pose for real breaks.

## Camera rule

If a robot's natural fold is ever hidden by the overhead camera, put the camera on the side that keeps the fold clear. Real robot-vs-robot uses a second camera if needed (the first rotated 180 deg about the board centre, behind the other robot; a point is hidden only when both cameras lose it, `imaging.UnionOcclusion`, `imaging.place_camera_like`). As of 2026-11-18 both robots fold naturally with the standard single camera, once `Skills.go_home` can return along arcs: the folded arm's direct joint-space return sweeps its gripper through the board slab (-20 mm), the arcs of `leave_home` (now also tried in reverse by `go_home`) avoid it. See also `src/pieces/camera/README.md`.

Study (57 mm, 25 mm border; `scripts/restpose_cam2.py`): shapes x pan, 3,456 combinations; single robot with the standard camera: 4 pass (all the tent at pan -110 deg); two robots with a second camera (union of the two views, robot 1 with the same joint angles): 682 pass, including both pan signs. The extra camera gives freedom, it is not needed for the fold. The mirrored-lens single camera variant (`imaging.place_camera_like(mode='mirror_x')`) gave 0 passes in the same scan; I did not investigate why (the clock stands on the +x side, which breaks the left/right symmetry of the scene) because the standard camera already works.

## Reproduce

`python scripts/find_imaging_pose.py long 0.057 0.025 --arcs` (dibs, 1 core, 1.5 G, 10-40 min), `--verify` re-checks the stored pose, `--cool` only the cool-down pose, `scripts/imaging_merge.py` merges `results/ik_chess/restpose/raw/*.json` into the JSON and prints the tables, `scripts/render_restpose.py`, `scripts/restpose_clip.py`.
