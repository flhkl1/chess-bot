"""Render the modifier boxes of tools/modifier_specs.json over the part silhouettes (top view x-y and side view) for a visual check.
usage: render_modifiers.py out.png"""
import json, sys, pathlib, numpy as np, trimesh
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
ROOT = pathlib.Path(__file__).resolve().parents[1]; S = json.load(open(ROOT / "tools/modifier_specs.json"))["plates"]
plates = [p for p in ("1_forearm_plus150", "1_upper_arm_plus140") if p in S]
fig, axs = plt.subplots(len(plates), 2, figsize=(16, 4.2 * len(plates)))
col = {"100%": "#c0392b", "30%": "#e67e22", "40%": "#e67e22"}
for r, pn in enumerate(plates):
    m = trimesh.load(ROOT / S[pn]["stl"][0]); v = m.vertices
    for c, (a, b, nm) in enumerate(((0, 1, "top view (x-y, the bed plane)"), (0, 2, "side view (x-z, z = build height)"))):
        ax = axs[r][c]; ax.scatter(v[:, a], v[:, b], s=0.2, c="#555", alpha=0.35)
        for bx in S[pn]["boxes"]:
            lo, hi = bx["min"], bx["max"]; st = bx["settings"]
            ax.add_patch(Rectangle((lo[a], lo[b]), hi[a] - lo[a], hi[b] - lo[b], fill=True, alpha=0.25, color=col.get(st["sparse_infill_density"], "#2980b9"), lw=1.5))
            ax.text((lo[a] + hi[a]) / 2, hi[b] + 1, f"{bx['name']}\n{st['wall_loops']} walls, {st['sparse_infill_density']}", ha="center", va="bottom", fontsize=7)
        ax.set_aspect("equal"); ax.set_title(f"{pn}: {nm}", fontsize=9); ax.set_xlabel("xyz"[a] + " (mm)"); ax.set_ylabel("xyz"[b] + " (mm)")
plt.tight_layout(); plt.savefig(sys.argv[1], dpi=110); print("wrote", sys.argv[1])
