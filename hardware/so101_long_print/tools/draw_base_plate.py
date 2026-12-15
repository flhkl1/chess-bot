"""Drawing of the 250 x 250 x 12 mm base plate: pan axis 45 mm from the front edge, SO-101 base footprint, spring-post sweep, clamp zones.
Base footprint from the arm model (so101_ext125.xml, PR #44): x -22.4..64.6 (rear..front), y -55.3..55.3, pan axis at x = 38.8.
usage: draw_base_plate.py out.png out.svg"""
import sys, numpy as np, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle
fig, ax = plt.subplots(figsize=(8.5, 9.5)); P = 250.0; cx = P / 2; cy = P - 45.0       # pan axis: centred left-right, 45 mm from the FRONT (board) edge = top of the drawing
ax.add_patch(Rectangle((0, 0), P, P, fc="#e8d2a6", ec="k", lw=2))
rear, front, half = 38.8 + 22.4, 64.6 - 38.8, 55.3
ax.add_patch(Rectangle((cx - half, cy - rear), 2 * half, rear + front, fc="#9bb6d3", ec="#335", lw=1.5, alpha=0.85))   # arm +x (to the board) = up in the drawing
ax.plot([cx], [cy], "r+", ms=22, mew=2); ax.annotate("pan axis (shoulder_pan)\n45 mm from the front edge", (cx + 8, cy + 6), fontsize=9, color="r")
ax.add_patch(Circle((cx, cy), 79.6, fill=False, ls="--", ec="#c33", lw=1.2)); ax.text(cx, 72, "dashed circle: radius 79.6 mm around the pan axis, the path of the spring post (behind the arm);\nkeep it clear (no clamp, cable or wall inside it)", fontsize=8, color="#c33", ha="center", va="top")
for sx in (0, 1):
    for sy in (0, 1):
        x, y = 20 + sx * 210, 20 + sy * 210
        ax.add_patch(Circle((x, y), 6, fc="#fff", ec="#080", lw=2)); ax.plot([x - 4, x + 4], [y, y], "g-", lw=1); ax.plot([x, x], [y - 4, y + 4], "g-", lw=1)
ax.text(cx, 24, "4 hold-downs, to a FIXED SOLID bench top only: O5.5 holes 20 mm in; M4 bolt + O12 washer + nut below,\nor M4 T-nut with the FLANGE ON THE UNDERSIDE (>= 1 kN).\nNever #8 x 45; never a T-nut flange on top", ha="center", fontsize=8, color="#080")
for sx in (-1, 1): ax.plot([cx + sx * 39.5], [cy - 14], "ko", ms=7, mfc="none")
ax.text(cx, 118, "SO-101 base footprint 110.6 x 87 mm. Bolt it through its own two slots (about 9 x 17.5 mm):\nset the printed base on the plate, mark through the slots, drill; M5 x 30 bolts + washers +\nM5 T-nuts (flange under the plate), 20 mm clear of the rear edge.\n(circles = indicative slot positions only; mark from the real part)", ha="center", va="top", fontsize=8)
ax.annotate("", (0, -14), (P, -14), arrowprops=dict(arrowstyle="<->")); ax.text(cx, -28, "250 mm", ha="center"); ax.annotate("", (-14, 0), (-14, P), arrowprops=dict(arrowstyle="<->")); ax.text(-32, P / 2, "250 mm", va="center", rotation=90)
ax.annotate("", (P + 14, P), (P + 14, cy), arrowprops=dict(arrowstyle="<->")); ax.text(P + 18, (P + cy) / 2, "45", fontsize=9, va="center")
ax.text(cx, P + 10, "FRONT: toward the board. The plate must not overhang the board border:\npan axis 100 mm from the nearest board edge (the plate front edge is then 55 mm from it).", ha="center", fontsize=9, color="#a00")
ax.text(cx, P + 38, "Base plate: 250 x 250 x 12 mm plywood (or MDF), about 0.7 kg", ha="center", fontsize=11, fontweight="bold")
ax.set_xlim(-48, P + 36); ax.set_ylim(-45, P + 52); ax.set_aspect("equal"); ax.axis("off")
fig.savefig(sys.argv[1], dpi=130, bbox_inches="tight"); fig.savefig(sys.argv[2], bbox_inches="tight")
