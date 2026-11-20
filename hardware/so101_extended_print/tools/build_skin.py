"""Printed TPU 95A friction skin for the slim fingertip pad faces (optional; issue: friction skin).
Pad face of the slim jaws (FINGERTIPS.md): flat at x = -7.9 for the first 19 mm from the tip bottom (fixed jaw; the moving jaw's pad is the mirror), blade full width 7.0 + 0.24 s (s from the tip bottom).
Skin: a flat 0.8 mm TPU pad, s = 4 .. 18.5 mm (the grasp point of the planner is the TCP at s = 6.2 mm; the pad stops 0.5 mm before the 19 mm step), full width 6.0 + 0.24 s
(1 mm narrower than the blade so the edges stay on the flat face), corners R 1.0 mm.  Bonded with a thin cyanoacrylate gel or 0.1 mm double-sided tape; it adds 0.8 mm per pad.
Four pads are on the plate (2 + 2 spares), printed flat on the bed in TPU 95A: 4 layers of 0.2 mm.   python build_skin.py -> stl/fingertips/Fingertip_skin_TPU_0.8mm.stl, drawings/skin_template.png (1:1)
"""
import pathlib, numpy as np, trimesh
from shapely.geometry import Polygon
ROOT = pathlib.Path(__file__).resolve().parents[1]
T, S0, S1 = 0.8, 4.0, 18.5
def pad_poly():
    w = lambda s: 6.0 + 0.24 * s
    pts = [(-w(S0) / 2, S0), (w(S0) / 2, S0), (w(S1) / 2, S1), (-w(S1) / 2, S1)]
    return Polygon(pts).buffer(-1.0, join_style=1).buffer(1.0, join_style=1)        # corners R 1.0
P = pad_poly(); parts = []
for k in range(4):
    m = trimesh.creation.extrude_polygon(P, T); m.apply_translation([k * 14.0, -S0, 0]); parts.append(m)       # pad axis along y on the plate, 14 mm pitch
body = trimesh.util.concatenate(parts)
out = ROOT / "stl/fingertips"; out.mkdir(exist_ok=True, parents=True); body.export(out / "Fingertip_skin_TPU_0.8mm.stl")
print("watertight each:", all(p.is_watertight for p in parts), "extents", np.round(body.extents, 1).tolist(), "area per pad mm2", round(P.area, 1), "mass 4 pads g", round(body.volume * 1.21e-3, 2))
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
fig = plt.figure(figsize=(40 / 25.4, 30 / 25.4), dpi=300); ax = fig.add_axes([0, 0, 1, 1])      # 1:1 when printed at 100%: the axes below span 40 x 30 mm
x, y = P.exterior.xy; ax.fill(x, y, fc="#cccccc", ec="k", lw=0.6); ax.set_xlim(-20, 20); ax.set_ylim(0, 30); ax.set_aspect("equal"); ax.axis("off")
ax.text(0, 25, "skin template 1:1\n(cut 2 pads; thin side = tip)", ha="center", fontsize=4); ax.plot([-15, -5], [2, 2], "k-", lw=0.8); ax.text(-10, 3.2, "10 mm", ha="center", fontsize=4)
fig.savefig(ROOT / "drawings/skin_template.png", dpi=300); print("template written")
