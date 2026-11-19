"""Render stock vs slim fingertips (sections in the gripper frame, a king grasp with neighbours, 3D tips) and the clearance chart.
  python -I tools/render_fingertips.py [clearance.json]  -> drawings/fingertips_geometry.png, drawings/fingertips_clearance.png"""
import json, pathlib, sys
import numpy as np, trimesh
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon as MPoly, Circle
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import fingertip_clearance as C

DR = HERE.parent / "drawings"
STOCK, SLIM, INK = "#9aa0a6", "#1f77b4", "#222222"


def sec_poly(m, axis, val):
    o = [0, 0, 0]; n = [0, 0, 0]; o[axis] = val; n[axis] = 1
    s = m.section(plane_origin=o, plane_normal=n)
    return [e for e in s.discrete] if s is not None else []


def geometry_figure():
    G = C.load_grippers()
    name, L, pitch = "fide_c02", "K", 45.0
    h, zc, r = C.piece(name, L)
    gh = C.GRASP_H[L] / C.KRIP_H[L] * h; rg = float(np.interp(gh, zc, r))
    q = C.close_q(G["stock"]["mov"], 2 * rg)
    fig = plt.figure(figsize=(15, 8.5)); fig.patch.set_facecolor("white")
    ax = fig.add_subplot(1, 3, 1)
    xc = -7.9 + rg
    for tag, col, a in (("stock", STOCK, 0.9), ("slim", SLIM, 0.75)):
        for part in ("fix", "mov"):
            m = G[tag][part] if part == "fix" else C.mov_at(G[tag]["mov"], q)
            for e in sec_poly(m, 1, -0.2):
                ax.add_patch(MPoly(np.c_[e[:, 0] - xc, e[:, 2] + 98.1 - 0 + gh - gh][:, :2], closed=True, fc=col if tag == "stock" else "none", ec=col if tag == "stock" else SLIM, lw=0.8 if tag == "stock" else 1.6, alpha=a))
    # pieces at grasp: king (centre) and Q/B neighbours at +-pitch, silhouettes shifted so the TCP height is z=0 mm
    z0 = -gh
    for dx, L2, st in ((0, "K", "#444"), (-pitch, "Q", "#bbb"), (pitch, "B", "#bbb")):
        h2, zc2, r2 = C.piece(name, L2)
        xs = np.r_[r2, 0.0]; zs = np.r_[zc2, h2]
        pts = np.r_[np.c_[dx - xs, zs + z0][::-1], np.c_[dx + xs, zs + z0]]
        ax.add_patch(MPoly(pts, closed=True, fc=st, ec="k", lw=0.6, alpha=0.45))
    ax.axhline(z0, color="brown", lw=1); ax.text(-70, z0 - 4, "board", color="brown", fontsize=8)
    ax.set_xlim(-75, 75); ax.set_ylim(z0 - 8, 80); ax.set_aspect("equal"); ax.grid(alpha=0.3)
    ax.set_title(f"Side view y=0 (closing axis horizontal): FIDE king grasp, {pitch:.0f} mm squares\ngrey = stock jaws, blue outline = slim; 0 = TCP height", fontsize=9)
    ax.set_xlabel("closing axis x (mm), piece axis at 0"); ax.set_ylabel("height above TCP (mm)")
    # 2: cross sections at s = 5, 15, 30 mm from the tip (width vs thickness)
    ax2 = fig.add_subplot(1, 3, 2)
    fol_s, fol_n = G["stock"]["fix"], G["slim"]["fix"]
    for k, s in enumerate((5, 15, 30)):
        zz = -104.3 + s
        for tag, col, fill in (("stock", STOCK, True), ("slim", SLIM, False)):
            for part in ("fix", "mov"):
                m = G[tag][part] if part == "fix" else G[tag]["mov"]
                m = m if part == "fix" else C.mov_at(m, q)
                for e in sec_poly(m, 2, zz):
                    xy = np.c_[e[:, 0] - xc, e[:, 1] + 0.0 + k * 0]
                    ax2.add_patch(MPoly(xy + [0, -26 * k], closed=True, fc=col if fill else "none", ec=col if fill else SLIM, lw=0.6 if fill else 1.6, alpha=0.9 if fill else 1))
        ax2.text(-33, -26 * k + 8, f"{s} mm above tip", fontsize=8)
    ax2.set_xlim(-40, 40); ax2.set_ylim(-70, 14); ax2.set_aspect("equal"); ax2.grid(alpha=0.3)
    ax2.set_title("Horizontal sections of both jaws (closing axis x, finger width y)", fontsize=9); ax2.set_xlabel("x (mm)"); ax2.set_ylabel("y (mm, rows offset)")
    # 3: 3D tips
    ax3 = fig.add_subplot(1, 3, 3, projection="3d")
    light = np.array([0.4, -0.5, 0.8]); light /= np.linalg.norm(light)
    for tag, col, off in (("stock", STOCK, -42.0), ("slim", SLIM, 42.0)):
        for part in ("fix", "mov"):
            m = (G[tag][part] if part == "fix" else C.mov_at(G[tag]["mov"], q)).copy()
            t = m.triangles
            keep = t[:, :, 2].max(1) < -104.3 + 62
            tri = t[keep] + [off, 0, 0]
            nrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]); nrm /= np.linalg.norm(nrm, axis=1, keepdims=True) + 1e-12
            sh = 0.35 + 0.65 * np.clip(nrm @ light, 0, 1)
            fc = np.array(matplotlib.colors.to_rgb(col))[None, :] * sh[:, None]
            ax3.add_collection3d(Poly3DCollection(tri, facecolors=fc, edgecolors="none"))
    ax3.set_xlim(-75, 75); ax3.set_ylim(-35, 35); ax3.set_zlim(-106, -40); ax3.set_box_aspect((150, 70, 66))
    ax3.view_init(elev=22, azim=-62); ax3.set_title("Jaw tips, first 62 mm (left stock, right slim), closed on the king neck", fontsize=9)
    ax3.set_xlabel("x"); ax3.set_ylabel("y"); ax3.set_zlabel("z")
    fig.tight_layout(); fig.savefig(DR / "fingertips_geometry.png", dpi=110)


def clearance_figure(path):
    R = json.load(open(path))
    sets = ["bauhaus_2in", "club_3in", "fide_c02", "uscf_regulation", "wood_war_admiral_44"]
    fig, axs = plt.subplots(1, 4, figsize=(17, 5), sharey=True)
    for ax, pitch in zip(axs, (35, 45, 50, 57)):
        for si, sname in enumerate(sets):
            for pi, L in enumerate("KQRBNP"):
                rows = {g: [r for r in R if r["set"] == sname and r["pitch"] == pitch and r["piece"] == L and r["tilt"] == 0.0 and r["grip"] == g][0] for g in ("stock", "slim")}
                x = si * 8 + pi
                ax.bar(x - 0.2, max(rows["stock"]["file_axis"], -1), 0.4, color=STOCK); ax.bar(x + 0.2, max(rows["slim"]["file_axis"], -1), 0.4, color=SLIM)
        ax.axhline(5, color="r", ls="--", lw=1); ax.set_title(f"{pitch} mm squares", fontsize=10)
        ax.set_xticks([si * 8 + 2.5 for si in range(len(sets))]); ax.set_xticklabels([s.replace("_", "\n") for s in sets], fontsize=7)
    axs[0].set_ylabel("min gripper-to-neighbour clearance (mm),\njaws closing along the file; red = 5 mm target")
    fig.suptitle("Grey = stock jaws, blue = slim; bars K Q R B N P per set (model of tools/fingertip_clearance.py)", fontsize=10)
    fig.tight_layout(); fig.savefig(DR / "fingertips_clearance.png", dpi=100)


if __name__ == "__main__":
    geometry_figure()
    if len(sys.argv) > 1: clearance_figure(sys.argv[1])


def tables(path):
    """markdown tables: per set and pitch, worst piece (min over K Q R B N P) of the file-axis, rank-axis and best-yaw clearance, stock -> slim"""
    R = json.load(open(path)); out = []
    sets = ["bauhaus_2in", "club_3in", "fide_c02", "uscf_regulation", "wood_war_admiral_44"]
    for tilt in (0.0, 15.0):
        for key, label in (("file_axis", "jaws close along the file (pawn row ahead, board edge behind)"), ("rank_axis", "jaws close along the rank (a back-rank piece on each side)"), ("best", "best of 24 headings")):
            out.append(f"\n**Lean {tilt:.0f} deg, {label}; worst of the six piece types, mm, stock -> slim** (worst piece in brackets)\n")
            out.append("| set | 35 mm | 45 mm | 50 mm | 57 mm |\n|---|---|---|---|---|")
            for s in sets:
                row = [s]
                for p in (35, 45, 50, 57):
                    d = {g: min(((r[key], r["piece"]) for r in R if r["set"] == s and r["pitch"] == p and r["tilt"] == tilt and r["grip"] == g)) for g in ("stock", "slim")}
                    row.append(f"{d['stock'][0]:.1f} -> {d['slim'][0]:.1f} ({d['slim'][1]})")
                out.append("| " + " | ".join(row) + " |")
    return "\n".join(out)


if __name__ == "__main__" and len(sys.argv) > 2 and sys.argv[2] == "tables":
    print(tables(sys.argv[1]))
