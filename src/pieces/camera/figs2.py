"""Candidate-camera figures: top-down plan, simulated views with occlusion colouring and the arm, options table.
python figs2.py OUTDIR final_cams.json"""
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import armgeom
from geom import BOARD_CY, CELL, K, Cam, uv_to_world, BOARD_TOP
from render import build_scene, occlusion

plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False, "figure.dpi": 110})
COL = {"kripner": "#718096", "B": "#2b6cb0", "A": "#dd6b20", "C": "#2f855a", "S": "#805ad5"}


def key(name):
    return "kripner" if name == "kripner" else name[0]


def topdown(cands, out, show, swept, title_extra=""):
    fig, ax = plt.subplots(figsize=(8, 8.5))
    for f, c, lab in swept:
        d = np.load(f)
        sp = d["pts"].astype(float)
        ax.scatter(sp[::3, 0], sp[::3, 1], s=2, color=c, label=f"{lab} working volume (sampled poses), tip reach {float(d['reach_y']):.0f} mm", zorder=1)
    h = 4 * CELL
    ex = 460 * CELL / 30.9
    for i in range(8):
        for j in range(8):
            ax.add_patch(plt.Rectangle((-h + i * CELL, BOARD_CY - h + j * CELL), CELL, CELL, color="#e2d6bf" if (i + j) % 2 else "#8a6d4b", zorder=2))
    for i, f in enumerate("hgfedcba"):
        ax.text(-h + (i + 0.5) * CELL, BOARD_CY - h - 10, f, ha="center", va="top", fontsize=8, zorder=3)
    ax.text(0, BOARD_CY + h + 8 * CELL / 30.9, "rank 1 (White, human player)", ha="center", fontsize=8)
    ax.text(0, BOARD_CY - h - 28, "rank 8 (Black, robot side)", ha="center", va="top", fontsize=8)
    ax.add_patch(plt.Rectangle((-45, -45), 90, 90, color="#4a5568", zorder=4)); ax.text(0, -60, "arm base", ha="center", va="top", fontsize=9)
    for g in cands:
        if g["name"] not in show:
            continue
        c = COL[key(g["name"])]
        x, y, z = g["lens"]
        ax.scatter([x], [y], s=140, color=c, edgecolor="black", zorder=6, marker="*" if g["name"] == "kripner" else "o")
        ax.annotate("", xy=(0.45 * 0 + (x + (g["look_at"][0] - x) * 0.18), y + (g["look_at"][1] - y) * 0.18), xytext=(x, y), arrowprops=dict(arrowstyle="->", color=c, lw=1.8), zorder=5)
        lab = {"kripner": "current (Kripner)", "B1_small_move_e47": "B", "B2_smaller_move_e52": "B-lite", "S_side90_e45": "side", "A_corner225_e45": "A", "C_far315_e45": "C far corner", "C_corner135_e45": "C arm-side"}.get(g["name"], g["name"])
        off = {"kripner": (-14, -75), "A_corner225_e45": (14, 22), "B1_small_move_e47": (14, -20), "B2_smaller_move_e52": (14, -20)}.get(g["name"], (14, 14))
        ax.text(x + off[0] * CELL / 30.9, y + off[1] * CELL / 30.9, f"{lab}\nlens z={z:.0f} mm\nelev {g['elev_pose']:.0f} deg", fontsize=8, color=c, zorder=7, fontweight="bold")
    ax.set_xlim(-ex, ex); ax.set_ylim(-110 * CELL / 30.9, BOARD_CY + 4 * CELL + 200 * CELL / 30.9); ax.set_aspect("equal"); ax.invert_xaxis()
    ax.set_xlabel("x (mm; +x = file a side, drawn on the left)"); ax.set_ylabel("y (mm, away from the arm)")
    ax.set_title("Top-down plan: camera lens positions (arrow = aim), board and arm working volume" + title_extra, fontsize=10)
    ax.legend(loc="lower right", fontsize=8, markerscale=4)
    fig.tight_layout(); fig.savefig(out); plt.close(fig)


def views(cands, out, show, pos):
    items = build_scene([tuple(p) for p in pos["pieces"]], cands[0].get("king_mm", 63.0))
    fig, axs = plt.subplots(2, 2, figsize=(12, 7))
    for ax, name in zip(axs.ravel(), show):
        g = next(c for c in cands if c["name"] == name)
        cam = Cam(g["lens"], g["look_at"])
        img = np.full((360, 640, 3), 236, np.uint8)
        occ = occlusion(items, cam, K)
        for o in occ:
            col = (80, 170, 100) if o["vis"] >= .8 else (240, 170, 60) if o["vis"] >= .5 else (210, 60, 60)
            img[o["mask"] > 0] = col
        for nm, a in (("HOME", 0.35), ("READY", 0.85)):
            q, j = armgeom.pose_q(nm); V, F = armgeom.arm_mesh(q, j)
            D = armgeom.depth_image(V, F, cam, step=2)
            m = np.isfinite(D)
            img[m] = (img[m] * (1 - a) + np.array([70, 70, 90]) * a).astype(np.uint8)
        ax.imshow(img)
        for u in range(9):
            for a, b in (((u, 0), (u, 8)), ((0, u), (8, u))):
                p, _ = cam.proj(uv_to_world(np.array([a[0], b[0]], float), np.array([a[1], b[1]], float)))
                ax.plot(p[:, 0] / 2, p[:, 1] / 2, color="black", lw=0.5)
        ax.set_xlim(0, 640); ax.set_ylim(360, 0); ax.axis("off")
        pc = np.mean([o["vis"] < .8 for o in occ]) * 100
        ax.set_title(f"{name}: elev {g['elev_pose']:.0f} deg, az {g['az_pose']:.0f}; this position {pc:.0f}% under 80% visible", fontsize=9)
    fig.suptitle("Simulated views of one dense position. Green >=80% visible, orange 50-80%, red <50%. Dark grey: arm at READY (solid) and folded HOME (faint)", fontsize=10)
    fig.tight_layout(); fig.savefig(out); plt.close(fig)


if __name__ == "__main__":
    out = Path(sys.argv[1]); cands = json.load(open(sys.argv[2]))
    P = json.load(open("results/pieces/camera/positions.json"))
    pos = next(p for p in P if len(p["pieces"]) >= 30)
    tag = sys.argv[3]
    SW = [(f"results/pieces/camera/swept_stock_{tag}.npz", "#cbd5e0", "stock arm"), (f"results/pieces/camera/swept_extended_{tag}.npz", "#fbb6b6", "extended arm")]
    shown = [n for n in ["kripner", "B1_small_move_e47", "A_corner225_e45", "C_far315_e45", "C_corner135_e45"] if any(c["name"] == n for c in cands)]
    topdown(cands, out / f"fig_topdown_{tag}.png", shown, SW, f" ({'30.9' if tag == '30' else '50'} mm squares)")
    views(cands, out / f"fig_views_{tag}.png", shown[:4], pos)
