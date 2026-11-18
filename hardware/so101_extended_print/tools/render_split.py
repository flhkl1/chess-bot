"""Renders of the split links: assembled, exploded, and the bed-fit sketch (MK3S+ 250 x 210, X1C 256 x 256, 180 x 180, 10 mm margin).
usage: render_split.py <repo root>  -> results/print_kit/feh/40_..., 28_..., 29_..., and drawings/split_*.png"""
import sys, pathlib, json, numpy as np, trimesh, matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
ROOT = pathlib.Path(__file__).resolve().parents[1]; REPO = pathlib.Path(sys.argv[1]); FEH = REPO/"results/print_kit/feh"; (FEH/"captions").mkdir(parents=True, exist_ok=True)
spec = json.load(open(ROOT/"tools/split_spec.json")); AS = ROOT/"stl/split/assembled"
COL = {"A": "#4477aa", "B": "#d98a2b", "P": "#7a7a7a"}
def shade(m): n = m.face_normals; l = np.array([0.4, -0.5, 0.8]); l /= np.linalg.norm(l); return np.clip(n @ l, 0, 1) * 0.65 + 0.3
def draw(ax, parts, elev, azim):
    allv = []
    for m, c in parts:
        base = np.array(matplotlib.colors.to_rgb(c)); fc = np.clip(base[None, :] * shade(m)[:, None], 0, 1)
        ax.add_collection3d(Poly3DCollection(m.triangles, facecolors=fc, edgecolors="none")); allv.append(m.bounds)
    b = np.array(allv); lo, hi = b[:, 0].min(0), b[:, 1].max(0)
    ax.set_xlim(lo[0], hi[0]); ax.set_ylim(lo[1], hi[1]); ax.set_zlim(lo[2], hi[2]); ax.set_proj_type("ortho"); ax.set_box_aspect(np.array(hi - lo, dtype=float), zoom=1.0); ax.view_init(elev, azim); ax.set_axis_off()
def load(key):
    a = spec[key]["long_axis"]; ax_i = 1 if a == "y" else 0
    g = lambda n: trimesh.load(AS/f"{key}_{n}_assembled.stl", force="mesh")
    A, B, P = g("split_A"), g("split_B"), g("splice_plates")
    # rotate so the long axis is X for drawing
    T = trimesh.transformations.rotation_matrix(-np.pi / 2, [0, 0, 1]) if ax_i == 1 else np.eye(4)
    for m in (A, B, P): m.apply_transform(T)
    lo = np.min([m.bounds[0] for m in (A, B, P)], axis=0)
    for m in (A, B, P): m.apply_translation(-lo)
    return A, B, P, trimesh.load(ROOT/spec[key]["source"], force="mesh").apply_transform(T)
for i, (key, d) in enumerate(spec.items()):
    A, B, P, one = load(key); title = d["link"]
    fig = plt.figure(figsize=(14, 14), dpi=80, facecolor="white"); fig.suptitle(f"Two-piece {title}: assembled and exploded", fontsize=16, x=0.03, ha="left", y=0.995, fontweight="bold")
    ax = fig.add_axes([0.1, 0.5, 0.8, 0.43], projection="3d"); draw(ax, [(A, COL["A"]), (B, COL["B"]), (P, COL["P"])], 38, -38); fig.text(0.5, 0.945, "assembled (blue piece A, orange piece B, grey = 4 inset fish plates; 8 dowel pins + 8 M3 bolts)", ha="center", fontsize=11)
    ex = []; dl = 55.0
    Ae = A.copy(); Ae.apply_translation([-dl, 0, 0]); Be = B.copy(); Be.apply_translation([dl, 0, 0]); ex += [(Ae, COL["A"]), (Be, COL["B"])]
    # plates: top plates (z high) lifted, bottom plates lowered
    pl = P.copy().split(only_watertight=False); zc = P.bounds.mean(0)[2]
    for q in pl:
        q = q.copy(); q.apply_translation([0, 0, 38.0 if q.bounds.mean(0)[2] > zc else -38.0]); ex.append((q, COL["P"]))
    ax2 = fig.add_axes([0.1, 0.04, 0.8, 0.43], projection="3d"); draw(ax2, ex, 32, -38); fig.text(0.5, 0.485, "exploded: pieces apart along the link, top plates up, bottom plates down (nut pockets are in the rail cores)", ha="center", fontsize=11)
    ext = d["piece_extents_on_bed_mm"]
    fig.text(0.03, 0.01, f"cut at {d['cut_long_coordinate_mm']} mm; pieces on the bed: A {ext['A'][0]:.0f} x {ext['A'][1]:.0f}, B {ext['B'][0]:.0f} x {ext['B'][1]:.0f} mm; 8 x M3 x 20 + nyloc; max deviation from the one-piece STL {d['check']['max_dev_mm']:.1f} mm (screw-head counterbores), mean {d['check']['mean_dev_mm']:.3f} mm", fontsize=9, family="monospace")
    name = f"{40+i}_split_{key}"; fig.savefig(FEH/f"{name}.png"); plt.close(fig)
    (FEH/"captions"/f"{name}.txt").write_text(f"Two-piece {title}.\nButt splice with a printed tenon/mortise key and four inset fish plates (8 x M3 x 20 socket screws and nyloc nuts), in the constant-section span away from the servo pockets and the spring ear.\nPieces: A {ext['A'][0]:.0f} x {ext['A'][1]:.0f} mm, B {ext['B'][0]:.0f} x {ext['B'][1]:.0f} mm: each fits the MK3S+ bed straight (and a 180 mm bed).\n")
# bed fit: every piece drawn from the same corner (they are printed one at a time), 10 mm margin dashed
fig, axs = plt.subplots(1, 3, figsize=(15, 5.4), dpi=100)
cols = ["#4477aa", "#d98a2b", "#3a9a5b", "#a04aa0"]
for ax, (nm, W, H) in zip(axs, (("Prusa MK3S+ (250 x 210)", 250, 210), ("Bambu X1C (256 x 256)", 256, 256), ("180 x 180 bed", 180, 180))):
    ax.add_patch(Rectangle((0, 0), W, H, fc="#f3f3f3", ec="k", lw=2)); ax.add_patch(Rectangle((10, 10), W - 20, H - 20, fc="none", ec="#c33", ls="--", lw=1.2))
    k = 0; ok = True
    for key, d in spec.items():
        for pn in ("A", "B"):
            e = d["piece_extents_on_bed_mm"][pn]; ox, oy = 10, 10
            fit = e[0] <= W - 20 and e[1] <= H - 20; ok &= fit
            ax.add_patch(Rectangle((ox, oy), e[0], e[1], fc="none", ec=cols[k], lw=2.2, ls=["-", "--", "-.", ":"][k])); k += 1
    ax.text(W / 2, H + 8, f"{nm}: {'all 4 pieces fit' if ok else 'DO NOT fit'}", ha="center", fontsize=11, fontweight="bold", color="#080" if ok else "#a00")
    ax.set_xlim(-5, W + 5); ax.set_ylim(-5, H + 22); ax.set_aspect("equal"); ax.axis("off")
sizes = "   ".join(f"{['solid','dashed','dash-dot','dotted'][i]}: {key.split('_')[0]} {pn} {d['piece_extents_on_bed_mm'][pn][0]:.0f} x {d['piece_extents_on_bed_mm'][pn][1]:.0f}" for i, (key, pn, d) in enumerate((kk, pp, dd) for kk, dd in spec.items() for pp in ("A", "B")))
fig.suptitle("Split link pieces on the print beds: one piece per print, straight, 10 mm margin (dashed red); the four outlines are drawn from the same corner", fontsize=11)
fig.text(0.5, 0.02, sizes + " mm", ha="center", fontsize=9, family="monospace"); fig.subplots_adjust(bottom=0.08, top=0.9); fig.savefig(ROOT/"drawings/split_bed_fit.png"); fig.savefig(FEH/"42_split_bed_fit.png")
(FEH/"captions/42_split_bed_fit.txt").write_text("Bed fit of the split link pieces (one piece per print). Dashed = 10 mm margin. Upper arm A 140 x 52, B 158 x 70; forearm A 156 x 65, B 140 x 52 mm: all fit the MK3S+ (250 x 210) straight and a 180 x 180 bed with the margin; the one-piece links (282 / 281 mm) fit only the X1C, diagonally.\n")
