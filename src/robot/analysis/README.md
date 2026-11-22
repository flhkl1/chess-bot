# 57 mm study: analysis code (issue #31, follow-up to the arm choice)

Question: what does it take to make 57 mm squares fully workable, with a "green" heat map (every square graspable at <= 15 deg tilt, pawn and king)? Results: `RESULTS.md` (entry "57 mm squares"), deck `results/arm_57mm/feh/`. Models: `src/robot/arms/` (`so101_ext100`, `so101_ext125`, `so101_extended_xj100` added; `build_variants.py`).

## Tools installed (no root)
| tool | where | how |
|---|---|---|
| gmsh 4.15.2, scikit-fem 12.0.2, meshio 5.3.5, pyamg 5.4.1 | `~/.local/opt/fea` (120 MB) | `uv pip install --python <venv python> --target ~/.local/opt/fea --link-mode copy gmsh scikit-fem meshio pyamg`; scripts do `sys.path.append("~/.local/opt/fea")` (appended, so the venv's numpy/scipy win) |
| MuJoCo 3.12 (venv) | `chess-bot/.venv` | inverse dynamics, collisions |
| FreeCAD + CalculiX | not installed | the user asked "and/or": the Python stack above does the FEA; FreeCAD's AppImage (~0.8 GB) was not worth the disk (15 GB free, shared) |

## Files
| file | what |
|---|---|
| `chain.py` | parametric planar chain: longer links (`du`, `df`), extra pitch joint + link (`xlink`), tool extension (`dtool`); reach maps validated against `kin.reach_map` (differences < 0.02% of cells) |
| `options57.py` | option sweeps (a) longer links, (c) extra joint, (d) base height / riser / overhang, (e) tool extension -> `options.json` |
| `refine_links.py` | minimum extra length for 57 mm and the upper/forearm split -> `refine.json` |
| `rail.py`, `gantry.py` | (b) rails: lateral, depth beside the board, depth behind White's edge, overhead boom over the board; stations -> `rail.json`, `gantry.json` |
| `riser_sweep.py` | riser height x base overhang with a minimum target radius of 80 mm -> `riser.json` |
| `all_green.py` | largest all-green (<= 15 deg) square size per option -> `all_green.json` |
| `heat_options.py` | top-down heat maps of the options at 57 mm -> `fig_heat_options.png` |
| `collide.py`, `collide_stations.py` | MuJoCo: arm + base against a board full of pieces (initial position and fully occupied random board) |
| `torques.py`, `spring.py` | MuJoCo inverse dynamics along pick-and-place trajectories (gravity, 60 g king, accelerations), 12 V stall comparison; effect of a shoulder spring |
| `fea_links.py` | voxel-hex FEA (scikit-fem, trilinear hex, AMG-CG) of the stock plate stretched by +0/+50/+125 mm, PLA and PETG, operating and servo-stall load cases |
| `stability.py` | base overturning moments, hold-down force, leader gravity torque |
| `plots57.py` | deck figures |

## Method notes and limits
- Reach: 3 sampled joints at 0.5 deg (1 deg with the extra joint), wrist_flex from the tilt; joint limits of the official MJCF; pan +-110 deg; targets at pawn-grasp (zb + 0.265 Hk) and king-grasp (zb + 0.65 Hk) heights; carry heights zb + 1.3 Hk + 15 mm (pawn) and zb + 1.65 Hk + 15 mm (king); tray and clock at z = 70 mm on two of four board sides. `R_MIN` = 80 mm keeps targets out from under an overhanging base. Rails/stations assume any station can serve any target (optimistic: ignores move time and the carriage footprint).
- Collisions: pieces are cylinders (base diameter 45% of the FIDE height); arm geoms are the models' collision meshes (convex hulls for the printed parts, convex decomposition for the gripper). The riser/boom structure itself is not modelled except for the arm base.
- Torques: servo damping and friction are zeroed (they model the servo), +10% for gear friction. The IK player's trajectories are not available, so trajectories are synthetic: min-jerk in joint space between solved waypoints, peak joint speed 1 and 2 rad/s.
- FEA: linear elastic, isotropic solid with a 0.7 stiffness knock-down for 20% gyroid infill; PLA E = 3000 MPa, yield 45 MPa in layer / 25 MPa across layers; PETG 1900 / 40 / 22 MPa (typical datasheet values, not measured). Voxel (staircase) surfaces over-state local stress a little at corners; peak stress is reported away from the supports (> 1.6 x 12 mm from the joint discs), where the voxel model is trustworthy. Screw bosses, servo pockets and layer adhesion are NOT resolved by this model: they are checked with hand calculations in the RESULTS entry.

## Results & presentation
- Entry "57 mm squares ..." in `RESULTS.md` (issue [#31](https://github.com/flhkl1/chess-bot/issues/31), PR [#44](https://github.com/flhkl1/chess-bot/pull/44); the earlier arm choice is PR [#34](https://github.com/flhkl1/chess-bot/pull/34)).
- Deck `results/arm_57mm/feh/`: `cd results/arm_57mm/feh && feh --caption-path captions --draw-filename --scale-down --auto-zoom --image-bg black -g 2300x1450 [0-9]*.png`
- Regenerate (each through `dibs submit --cpus 1 --mem 500M -- ...`; run from `src/robot/analysis`, outputs in `results/arm_57mm/`):
  `options57.py`, `refine_links.py`, `rail.py`, `gantry.py`, `riser_sweep.py`, `all_green.py`, `heat_options.py`, `collide.py` / `collide_stations.py`, `torques.py` then `spring.py`, `fea_links.py --stock <so101/assets> --h 2.5 --keep-fields --out ../../../results/arm_57mm/fea`, `stability.py`, then `plots57.py`.
- Related: arm models and `lengthen_stl.py` in `../arms/`; the print kit for the longer links and leader ([#32](https://github.com/flhkl1/chess-bot/issues/32), `hardware/so101_extended_print/`); the IK chess player ([#28](https://github.com/flhkl1/chess-bot/issues/28)).

## Board sizes (30.9-57 mm squares, final long arm)
`board_sizes.py` (kinematic sweep + MuJoCo self-collision and neighbour pieces; run through dibs, one job per square size: `python board_sizes.py --sizes 40 --tag _40 --out DIR`; `--rule new` evaluates at `layout.recommended_gap(border, square)`) and `plots_boards.py` (grid, checks matrix, margins vs king height). Results and the rule: the arms README section "Other board sizes"; data `results/arm_long/board_sizes.json`.
