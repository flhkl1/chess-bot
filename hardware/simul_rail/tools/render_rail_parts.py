"""Top views of the carriage plate (with the rail/block layout and base-frame lug patterns) and the printed parts -> drawings/rail_parts.png (docs/SIMUL_RAIL.md)."""
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import trimesh

OUT = Path(__file__).resolve().parents[1]
names = ["carriage_plate_across", "carriage_plate_along", "motor_mount", "belt_clamp", "idler_bracket", "endstop_flag"]
fig, axs = plt.subplots(1, 6, figsize=(26, 5), gridspec_kw=dict(width_ratios=[5, 5, 1.6, 0.8, 0.8, 0.9]))
for ax, n in zip(axs, names):
    m = trimesh.load(OUT / "stl" / f"{n}.stl")
    sec = m.section(plane_origin=[0, 0, m.bounds[0][2] + 1.0], plane_normal=[0, 0, 1])
    p2, _ = sec.to_2D()
    for e in p2.entities:
        pts = p2.vertices[e.points]
        ax.plot(pts[:, 0], pts[:, 1], "k-", lw=0.8)
    ax.set_aspect("equal"); ax.set_title(n + f"\n{(m.bounds[1]-m.bounds[0])[0]:.0f} x {(m.bounds[1]-m.bounds[0])[1]:.0f} mm", fontsize=9)
fig.tight_layout(); (OUT / "drawings").mkdir(exist_ok=True); fig.savefig(OUT / "drawings" / "rail_parts.png", dpi=110)
