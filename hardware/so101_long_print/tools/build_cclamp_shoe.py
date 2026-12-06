"""Printed shoe for a C-clamp pad on the stock base's rear side ear (issue #61, option 'two C-clamps').
The base's ear top is at 17.5 mm (+0.3 mm gap / 1 mm foam); the rotating bracket sweeps r < 50.7 mm above 18.6 mm, so the pad must sit at r >= 52 mm from the pan axis and half of it
hangs outside the ear.  The shoe is an L profile: an 8 mm top plate (pad seat at u = 12 mm; spans the ear edge) and a leg (u 28-38) down to the plate/table well outside the ear, so the clamp force splits between the ear
(about 71% of the clamp force: (33 - 12) / (33 - 3.5)) and the leg. Top plate bending at P = 1 kN: 6 N.m x ... = 22 MPa (ASA SF 2.3, in the layer plane).  Extruded 25 mm along the clamp-pad width; print lying on its side (the L profile flat on the bed, 25 mm tall): no supports, both load paths lie in the layers.
  python build_cclamp_shoe.py -> stl/cclamp_shoe/Cclamp_shoe.stl (one part; print two, flip one for the other side: it is symmetric about its mid-plane)"""
import pathlib, numpy as np, trimesh
from shapely.geometry import Polygon
ROOT = pathlib.Path(__file__).resolve().parents[1]
H_EAR = 17.8; T_PLATE = 8.0; X0 = 0.0          # local u: 0 = the pad seat's inner edge (over the ear, r >= 52 mm), outward positive
L_PLATE, LEG_X0, LEG_X1, WIDTH = 40.0, 28.0, 38.0, 25.0
prof = Polygon([(X0, H_EAR), (X0, H_EAR + T_PLATE), (L_PLATE, H_EAR + T_PLATE), (L_PLATE, H_EAR), (LEG_X1, H_EAR), (LEG_X1, 0.0), (LEG_X0, 0.0), (LEG_X0, H_EAR)])
m = trimesh.creation.extrude_polygon(prof, WIDTH)                 # profile in (u, v), extruded along z (the pad width)
m.apply_transform(trimesh.transformations.rotation_matrix(0, [0, 0, 1]))
# keep the plate out of the bracket sweep (r < 50.7 mm about the pan axis, +1.3 mm margin): subtract a vertical cylinder of r = 52 mm about the axis, which sits at local u = -47.5, w = 21.2 mm
# beyond the shoe centre line (the shoe is centred on z = 24 mm of the base frame, its inner edge at x = 47.5 mm; the pan axis is at z = 45.2 mm)
cyl = trimesh.creation.cylinder(radius=52.0, height=60.0, sections=180); cyl.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0])); cyl.apply_translation([-47.5, 0.0, WIDTH / 2 + 21.2])
m = trimesh.boolean.difference([m, cyl], engine="manifold")
out = ROOT / "stl/cclamp_shoe"; out.mkdir(exist_ok=True, parents=True); m.export(out / "Cclamp_shoe.stl")
print("watertight", m.is_watertight, "extents", np.round(m.extents, 1).tolist(), "volume cm3", round(m.volume / 1000, 2), "PLA g", round(m.volume * 1.24e-3, 1))
print("ear strip u 0..7 (centroid 3.5), pad centre u = 12, leg centroid u = 33: ear share", round((33 - 12) / (33 - 3.5), 2), "; plate bending at P = 1 kN:", round(6 * 0.71 * 1000 * 8.5 / (25 * T_PLATE ** 2), 1), "MPa")
