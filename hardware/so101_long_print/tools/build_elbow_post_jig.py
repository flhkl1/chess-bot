"""CONCEPT (#141, cb-eckd): printed drilling jig for the elbow spring post: a U-channel that slides over one upper-arm rail and guides a 5 mm bit
for the M5 cross-bolt (hole through the rail's 12-13 mm thickness at its mid-height).  Rail section from the as-printed STL slices: 12-13 mm thick x 24 mm tall.
The jig hugs the rail (web on the outer face with a 5.4 mm square guide hole, two 3 mm flanges over the 24 mm edges, 1 mm clearance each side), 30 mm long, so it
can slide along the rail and is clamped with a hand clamp or two rubber bands while drilling.  UNVERIFIED on the real part: print a 30 mm rail stub first.
Boxes only (no boolean engine needed); the square guide hole is 4 boxes around a 5.4 x 5.4 mm opening.  -> stl/concepts/elbow_post_drill_jig_concept.stl"""
import trimesh, pathlib
RT, RH, CL, W, L = 13.0, 24.0, 0.4, 3.0, 30.0           # rail thickness, rail height, clearance per side, wall, jig length
H = RH + 2 * CL; T = RT + CL                            # inner channel: height H (z), depth T (x)
G = 5.4
def box(x0, x1, y0, y1, z0, z1): return trimesh.creation.box(bounds=[[x0, y0, z0], [x1, y1, z1]])
parts = []
# web on the outer face (x from 0 to W), full height H + 2W, length L (y), square guide hole centred at (y = L/2, z = mid)
zc = (H + 2 * W) / 2; y0 = L / 2 - G / 2; y1 = L / 2 + G / 2; z0 = zc - G / 2; z1 = zc + G / 2
parts += [box(0, W, 0, y0, 0, H + 2 * W), box(0, W, y1, L, 0, H + 2 * W), box(0, W, y0, y1, 0, z0), box(0, W, y0, y1, z1, H + 2 * W)]
# flanges over the two 24 mm edges (z), reaching across the rail thickness
parts += [box(W, W + T, 0, L, 0, W), box(W, W + T, 0, L, H + W, H + 2 * W)]
# a 10 mm tall bush collar around the hole (4 boxes) for a longer guide
B = 8.0
parts += [box(-B, 0, y0 - 3, y0, zc - G / 2 - 3, zc + G / 2 + 3), box(-B, 0, y1, y1 + 3, zc - G / 2 - 3, zc + G / 2 + 3), box(-B, 0, y0, y1, z0 - 3, z0), box(-B, 0, y0, y1, z1, z1 + 3)]
m = trimesh.util.concatenate(parts); out = pathlib.Path(__file__).resolve().parents[1] / "stl/concepts/elbow_post_drill_jig_concept.stl"; m.export(out)
print(out, "bbox", m.bounding_box.extents.round(1), "hole centre from the rail's top edge (mm):", zc - W - CL, "(rail mid-height 12.0)")
