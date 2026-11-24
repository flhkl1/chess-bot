Simul-rail design visualisation (Blender + MuJoCo planner export)          issue #202, PR #213
RENDERED DESIGN VISUALISATIONS, NOT REAL FOOTAGE. Nothing here was built.

What it is
  sim_export2.py   plans ONE real move (or none) with the project's Skills/Player planner (oracle perception, long arm ext:140,150,
                   FIDE/other piece sets at absolute size, wrist housing from calib/, base height from the layout JSON) in the world
                   frame of hardware/simul_rail/layout_*.json and writes per-frame world poses of every visual geom. One process per case.
  build_scene2.py  Blender scene from the same JSON (tables / frame, strut bars or plywood top, beams, rails or V-wheels, carriage,
                   clocks, drag chain or cable loop, boards, pieces, the arm). Modes: still | anim | bench. Baked keyframes (Blender 4.4+
                   layered actions), EEVEE fast preset or Cycles.
  scene_static.py / scene_layout.py / scene_bwood.py   parts; make_cfg.py builds configs; games.py real-game positions; boards.py.
  sweep_R_*_results.txt   24 real-game moves at the R stop, 103.3 and 82.6 mm base (which execute, which fail and why).

Run (all heavy jobs through dibs):  python sim_export2.py <repo root> <out dir> <spec.json>
                                    blender -b -P build_scene2.py -- <cfg.json>        (DISPLAY needed for EEVEE)

Honest limits
  * Arm motion is the planner's, not hand keyframed. Moves needing a mid-move carriage hop (B / B-wood) are NOT planned yet (#220):
    those renders show the carriage and the base turning only.
  * Board 1 of R failed until the graveyard-tray placement fix (#241); the first R take skips it.
  * Drag chain links, cable loop, wheel and belt details are schematic where the design JSON gives no detail.
  * Videos are never committed; they live on Drive / YouTube.
