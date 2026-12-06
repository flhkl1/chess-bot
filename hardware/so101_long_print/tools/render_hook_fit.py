"""Plot the spring hook seated on the printed pin, from the generated STLs (issue #104). Writes drawings/spring_hook_fit.png.
Left: section across the pin in the spring plane (y = -18.3) with the hook wire for the nominal (8.5 mm) and minimum (7.5 mm) hook ID, and the flange outline.
Right: side view along x of the pin axis: collar, 4 mm hook gap, flange, and the hook wire (1.2 mm) at both ends of its play."""
import json, pathlib
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np, trimesh
from matplotlib.patches import Circle, Polygon as MP, Rectangle
ROOT = pathlib.Path(__file__).resolve().parents[1]
F = json.load(open(ROOT / "tools/spring_frames.json")); AX = np.array(F["lift_axis_world_mm"])
mesh = trimesh.load(ROOT / "stl/springs/world/arm_hook_posts_world.stl", force="mesh"); hook = np.array([AX[0] - 25.0, AX[1], AX[2] + 58.0])
WIRE = 1.2

def section(y):
    s = mesh.section(plane_origin=[hook[0], y, hook[2]], plane_normal=[0, 1, 0]); P, T = s.to_2D(); c = (np.linalg.inv(T) @ np.append(hook, 1))[:2]
    return [e - c for e in P.discrete if len(e) > 3 and np.linalg.norm(e.mean(0) - c) < 12]
fig, ax = plt.subplots(1, 2, figsize=(14, 6.6), gridspec_kw=dict(width_ratios=[1, 1.1]))
a = ax[0]
for poly, ls, col in ((section(-17.5), "-", "#d4a017"), (section(-22.0), "--", "#888")):
    for e in poly: a.add_patch(MP(e, closed=True, fill=(ls == "-"), fc=col, ec="k", lw=1.2, ls=ls, alpha=0.9 if ls == "-" else 1))
for id_, col, lab in ((8.5, "tab:blue", "hook ID 8.5 (nominal)"), (7.5, "tab:red", "hook ID 7.5 (minimum accepted)")):
    a.add_patch(Circle((0, 0), id_ / 2 + WIRE / 2, fill=False, ec=col, lw=WIRE * 2.6, alpha=0.55)); a.plot([], [], color=col, lw=4, label=lab)
cor = max(np.hypot(*e.T).max() for e in section(-17.5))
a.set_aspect("equal"); a.set_xlim(-8, 8); a.set_ylim(-8, 8); a.grid(alpha=.3)
a.set_title(f"Pin section at the spring plane: octagon A/F 6.0\n(corners {2*cor:.2f} mm); flange outline dashed (A/F 12)", fontsize=10); a.legend(loc="upper right", fontsize=8)
a.set_xlabel("mm (arm-plane coordinates)")
a.text(0, -7.3, f"radial clearance, pin corner to hook: {(7.5-2*cor)/2:.2f} mm (ID 7.5), {(8.5-2*cor)/2:.2f} mm (ID 8.5)", ha="center", fontsize=9)
b = ax[1]
y0 = -11.0; yc = -16.0; yp = -18.3; yfi = -20.0; yfo = -22.5          # base post: boss face, collar outer face, hook plane, flange inner / outer faces
b.add_patch(Rectangle((-5.5, yc), 11, y0 - yc, fc="#d4a017", ec="k")); b.text(0, (y0 + yc) / 2, "collar A/F 11", ha="center", va="center", fontsize=8)
b.add_patch(Rectangle((-3, yfi), 6, yc - yfi, fc="#e6b830", ec="k")); b.text(0, (yfi + yc) / 2 + 0.5, "pin A/F 6", ha="center", va="center", fontsize=8)
b.add_patch(Rectangle((-6, yfo), 12, yfi - yfo, fc="#d4a017", ec="k")); b.text(0, (yfo + yfi) / 2, "flange A/F 12", ha="center", va="center", fontsize=8)
for yy, col in ((yc - WIRE / 2 - 0.3, "tab:gray"), (yp, "tab:blue"), (yfi + WIRE / 2 + 0.3, "tab:gray")):
    for sgn in (-1, 1):
        b.add_patch(Circle((sgn * 4.25, yy), WIRE / 2, fc=col, ec="k", alpha=0.8))
b.annotate("", xy=(8, yc), xytext=(8, yfi), arrowprops=dict(arrowstyle="<->")); b.text(8.3, (yc + yfi) / 2, "hook gap\n4.0 mm", va="center", fontsize=8)
b.annotate("", xy=(-8, y0), xytext=(-8, yc), arrowprops=dict(arrowstyle="<->")); b.text(-12.3, (y0 + yc) / 2, "boss face\n(y = -11)", va="center", fontsize=8)
b.text(0, -9.9, "hook wire 1.2 mm: blue = hook plane (y = -18.3), grey = the two ends of its play", fontsize=8, ha="center")
b.set_xlim(-13, 13); b.set_ylim(-24, -9.0); b.set_aspect("equal"); b.grid(alpha=.3); b.set_title("Side view of the pin (y down the page):\nhook wire between collar and flange", fontsize=10); b.set_xlabel("mm")
fig.tight_layout(); fig.savefig(ROOT / "drawings/spring_hook_fit.png", dpi=130); print("wrote drawings/spring_hook_fit.png")
