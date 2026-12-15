"""Render every printable part as oriented for printing (iso + top + side) for the feh deck, with captions.
usage: render_parts.py <repo root>   (needs slicer/estimates_per_part.json)"""
import json, sys, pathlib, numpy as np, trimesh, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
ROOT = pathlib.Path(__file__).resolve().parents[1]; REPO = pathlib.Path(sys.argv[1])
OUT = REPO/"results/print_kit/feh"; CAP = OUT/"captions"; CAP.mkdir(parents=True, exist_ok=True)
est = json.load(open(ROOT/"slicer/estimates_per_part.json")); meta = json.load(open(ROOT/"tools/parts_meta.json"))

def shade(m, view_dir):
    n = m.face_normals; light = np.array([0.4, -0.6, 0.8]); light /= np.linalg.norm(light)
    d = np.clip(n @ light, 0, 1) * 0.65 + 0.3
    return d
def draw(ax, m, elev, azim, color, zoom=1.0):
    d = shade(m, None); base = np.array(matplotlib.colors.to_rgb(color))
    c = np.clip(base[None, :] * d[:, None], 0, 1)
    ax.add_collection3d(Poly3DCollection(m.triangles, facecolors=c, edgecolors="none"))
    b = m.bounds; ext = m.extents
    ax.set_xlim(b[0][0], b[1][0]); ax.set_ylim(b[0][1], b[1][1]); ax.set_zlim(b[0][2], b[1][2])
    ax.set_box_aspect(np.array(ext, dtype=float), zoom=zoom); ax.view_init(elev, azim); ax.set_axis_off()
    # bed outline at z=0 (outline only, so it never hides the part)
    xs = [b[0][0]-5, b[1][0]+5]; ys = [b[0][1]-5, b[1][1]+5]
    ax.plot([xs[0], xs[1], xs[1], xs[0], xs[0]], [ys[0], ys[0], ys[1], ys[1], ys[0]], [0]*5, color="#555555", lw=1.2)
def line_t(key, pk):
    e = est.get(key, {}).get(pk, {})
    return f"{e['time']}, {e['filament_g']:.0f} g (+{e['support_g']:.0f} g support)" if "time" in e else "n/a"
order = []
for key, mt in meta.items():
    f = ROOT/mt["file"]; m = trimesh.load(f, force="mesh"); order.append((key, mt, m))
    fig = plt.figure(figsize=(14, 7.2), dpi=100, facecolor="white")
    fig.suptitle(f"{mt['title']}", fontsize=18, x=0.03, ha="left", y=0.97, fontweight="bold")
    ax = fig.add_axes([0.0, 0.1, 0.55, 0.8], projection="3d"); draw(ax, m, 28, -60, mt["color"], 0.95); ax.set_title("print orientation (grey = bed)", fontsize=10)
    ax2 = fig.add_axes([0.55, 0.45, 0.45, 0.45], projection="3d"); draw(ax2, m, 90, -90, mt["color"], 0.9); ax2.set_title("top view", fontsize=10)
    ax3 = fig.add_axes([0.55, 0.08, 0.45, 0.3], projection="3d"); draw(ax3, m, 0, -90, mt["color"], 0.9); ax3.set_title("side view (z up)", fontsize=10)
    e = m.extents
    txt = (f"{mt['status']}   |   qty {mt['qty']}   |   size {e[0]:.0f} x {e[1]:.0f} x {e[2]:.0f} mm (z = height)\n"
           f"X1C: {line_t(key,'bambu_x1c')}     MK3S+: {line_t(key,'prusa_mk3s')}\nfile: {mt['file']}")
    fig.text(0.03, 0.025, txt, fontsize=11, family="monospace", va="bottom")
    name = f"{mt['n']:02d}_{key}"; fig.savefig(OUT/f"{name}.png"); plt.close(fig)
    cap = (f"{mt['title']}\n{mt['status']}; quantity {mt['qty']}; {mt['why']}\n"
           f"Printed as shown (z up), size {e[0]:.0f} x {e[1]:.0f} x {e[2]:.0f} mm.\n"
           f"Estimates (OrcaSlicer 2.5.1, 0.2 mm, 4 walls, 20% gyroid, tree supports, PLA): X1C {line_t(key,'bambu_x1c')}; MK3S+ {line_t(key,'prusa_mk3s')}.\n"
           f"File: {mt['file']}\n")
    (CAP/f"{name}.txt").write_text(cap); print(name)
