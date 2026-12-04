"""Plan-view diagram of the two-C-clamp hold-down (issue #61): where the clamps and shoes go (works) and the two placements that fail.
usage: render_cclamp_layout.py out.png   (base frame: x across, z along; pan axis (0, 45.2); rear = -z; table edge behind the base)"""
import sys, numpy as np, trimesh
sys.argv, out = sys.argv[:1], sys.argv[1]
sys.path.insert(0, str(__import__("pathlib").Path(__file__).parent)); import build_base_frame as B
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle, Polygon as MP
from shapely.geometry import box as sbox, Point as SPoint
O = np.array(B.base_outline(trimesh.load(B.BASE)).exterior.coords); RING = np.array(B.base_outline(trimesh.load(B.BASE)).buffer(5.6, join_style=2).exterior.coords)
AX = (0.0, 45.2)
fig, axs = plt.subplots(1, 3, figsize=(17, 6.2))
def base(ax, title, ok):
    ax.add_patch(MP(O, closed=True, fc="#dde3ea", ec="#33415c", lw=1.5)); ax.add_patch(Circle(AX, 50.7, fc="#f6c1c1", alpha=0.35, ec="#b03030", ls="--"))
    ax.plot(*AX, "k+", ms=12); ax.text(AX[0], AX[1] + 5, "pan axis", ha="center", fontsize=8)
    ax.text(0, 20, "rotating bracket sweep\nr < 50.7 mm: nothing here", ha="center", fontsize=8, color="#b03030")
    ax.axhline(-24, color="#8a5a2b", lw=5); ax.text(-95, -30, "table / desk edge (rear)", fontsize=8, color="#8a5a2b")
    ax.text(-95, 76, "front (board side)", fontsize=8)
    ax.set_xlim(-100, 100); ax.set_ylim(-40, 95); ax.set_aspect("equal"); ax.set_title(title, color=("#1b7a3a" if ok else "#b03030"), fontsize=11, fontweight="bold"); ax.set_xlabel("x across (mm)"); ax.set_ylabel("z along (mm), rear at the bottom")
def shoe(ax, side, z=24.0, ok=True):
    xs = side * 47.5; w = side * 40
    poly = sbox(min(xs, xs + w), z - 12.5, max(xs, xs + w), z + 12.5).difference(SPoint(*AX).buffer(52.0))     # plate trimmed to stay out of the bracket sweep
    ax.add_patch(MP(np.array(poly.exterior.coords), closed=True, fc="#bde0c8" if ok else "#f1c0c0", ec="#1b7a3a" if ok else "#b03030", alpha=0.85))
    ax.add_patch(Circle((side * 59.5, z), 10, fc="#4a90d9", alpha=0.8)); ax.text(side * 59.5, z - 1.5, "C-clamp\npad", ha="center", fontsize=7, color="w")
    ax.annotate("", xy=(side * 59.5, -24), xytext=(side * 59.5, z - 10), arrowprops=dict(arrowstyle="-", color="#4a90d9", lw=3)); 
base(axs[0], "WORKS: one clamp on each rear side ear", True); shoe(axs[0], -1); shoe(axs[0], 1)
axs[0].text(0, -34, "needs: shoes + >= 80 kgf each (350 N is enough for the working set only)", ha="center", fontsize=8)
base(axs[1], "FAILS: both clamps on ONE side", False); shoe(axs[1], 1, 10.0, False); shoe(axs[1], 1, 38.0, False)
axs[1].text(0, -34, "clamps within 3-5 mm of the tipping edge: needs 1.6 kN (working set) / 4.9 kN (envelope)", ha="center", fontsize=8)
base(axs[2], "FAILS: clamps over the printed locator ring", False)
axs[2].add_patch(MP(RING, closed=True, fc="none", ec="#7a4fa0", lw=2.5)); axs[2].text(0, 85, "printed ring (not connected to the base)", ha="center", fontsize=8, color="#7a4fa0")
for sd in (-1, 1): axs[2].add_patch(Circle((sd * 58, 24), 10, fc="#4a90d9", alpha=0.8))
axs[2].text(0, -34, "the clamp holds the ring down, not the base: no uplift capacity", ha="center", fontsize=8)
plt.tight_layout(); plt.savefig(out, dpi=105); print("wrote", out)
