"""Figures for the diagonal-camera study. python figs3.py OUTDIR  (reads results/pieces/camera/comp_<size>.json and the npz in SCRATCH)"""
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from complement_analyze import rel

plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False, "figure.dpi": 110})
AZS = [0, 45, 90, 135, 180, 225, 270, 315]
OV, DG = "#718096", "#dd6b20"


def best(o, min_clear=60.0):
    """Feasible placements (lens >= 60 mm from the arm volume), recommended one first.
    Preference: the far-RIGHT corner (azimuth 315: the human's left-hand side, away from a right-handed player's moving hand) unless the
    far-left one scores more than 0.015 higher; within the preferred family take the placement nearest the board whose score is within
    0.005 of that family's best (standing back raises clearance and costs pixels)."""
    ok = sorted(((k, v) for k, v in o["diag"].items() if v["lens_clear"] >= min_clear), key=lambda kv: -kv[1]["J"])
    if not ok:
        return ok
    cy = o["meta"]["board_cy"]
    dist = lambda v: float(np.linalg.norm(np.array(v["lens"]) - [0, cy, 23.5]))  # noqa: E731
    fam = lambda k: k.split("_")[2]  # noqa: E731
    pref = fam(ok[0][0])
    r315 = [kv for kv in ok if fam(kv[0]) == "315"]
    if r315 and r315[0][1]["J"] >= ok[0][1]["J"] - 0.015:
        pref = "315"
    famL = [kv for kv in ok if fam(kv[0]) == pref]
    top = famL[0][1]["J"]
    pick = min((kv for kv in famL if kv[1]["J"] >= top - 0.005), key=lambda kv: dist(kv[1]))
    ok.remove(pick); ok.insert(0, pick)
    return ok


def jmap(o, size, out):
    el = sorted({v["elev"] for v in o["diag"].values()}, key=float)
    el = sorted({round(float(k.split("_")[1])) for k in o["diag"] if k.count("_") == 2})
    M = np.full((len(el), 8), np.nan); X = np.zeros((len(el), 8), bool)
    for k, v in o["diag"].items():
        if k.count("_") != 2:
            continue
        _, e, a = k.split("_")
        i, j = el.index(round(float(e))), AZS.index(int(float(a)))
        M[i, j] = v["gain"] * 100; X[i, j] = v["lens_clear"] < 60
    fig, ax = plt.subplots(figsize=(8, 4.8))
    im = ax.imshow(M, origin="lower", aspect="auto", cmap="viridis")
    for i in range(len(el)):
        for j in range(8):
            if not np.isnan(M[i, j]):
                ax.text(j, i, "x" if X[i, j] else f"{M[i, j]:.0f}", ha="center", va="center", fontsize=8, color="white" if M[i, j] < np.nanmean(M) else "black")
    ax.set_xticks(range(8)); ax.set_xticklabels(AZS); ax.set_yticks(range(len(el))); ax.set_yticklabels(el)
    ax.set_xlabel("azimuth of the diagonal camera (0 = beyond White's side, 180 = arm side)"); ax.set_ylabel("elevation (deg, from the board centre)")
    ax.set_title(f"{size} mm squares: gain in fused reliability over the overhead camera alone (points)\nx = lens closer than 60 mm to the arm's working volume", fontsize=10)
    fig.colorbar(im, ax=ax, shrink=0.8); fig.tight_layout(); fig.savefig(out); plt.close(fig)


def squares(o, d, size, out):
    name, v = best(o)[0]
    ro, rd = rel(d, "overhead_0_0"), rel(d, name)
    rf = np.maximum(ro, rd); chosen = (rd > ro).astype(float)
    fig, axs = plt.subplots(1, 4, figsize=(15, 4.2))
    for ax, M, t, cm, vmax in ((axs[0], ro, "overhead camera reliability", "viridis", 1), (axs[1], rd, "diagonal camera reliability", "viridis", 1),
                               (axs[2], chosen, "better camera per square (orange = diagonal)", "coolwarm_r", 1), (axs[3], rf, "fused (best of the two)", "viridis", 1)):
        A = M[:, ::-1]                      # file a on the right, as seen from behind the arm
        ax.imshow(A, origin="upper", cmap=cm, vmin=0, vmax=vmax)
        for r in range(8):
            for c in range(8):
                ax.text(c, r, ("D" if A[r, c] > .5 else "O") if M is chosen else f"{A[r, c]*100:.0f}", ha="center", va="center", fontsize=7, color="white" if (M is not chosen and A[r, c] < .55) else "black")
        ax.set_xticks(range(8)); ax.set_xticklabels(list("hgfedcba"), fontsize=8); ax.set_yticks(range(8)); ax.set_yticklabels(range(1, 9), fontsize=8)
        ax.set_title(t, fontsize=9)
    fig.suptitle(f"{size} mm squares, diagonal camera at {name.replace('diag_', 'elev ').replace('_', ' az ', 1)}: rank 8 at the bottom (arm side). Numbers: expected pieces read right (%)", fontsize=10)
    fig.tight_layout(); fig.savefig(out); plt.close(fig)


def topdown(o, size, swp, out, ax=None):
    meta = o["meta"]; cell = meta["cell"]; cy = meta["board_cy"]
    own = ax is None
    if own:
        fig, ax = plt.subplots(figsize=(8.4, 8.6))
    sp = np.load(swp)["pts"].astype(float)
    ax.scatter(sp[::3, 0], sp[::3, 1], s=2, color="#fbb6b6", label="extended arm working volume (sampled poses)", zorder=1)
    h = 4 * cell
    for i in range(8):
        for j in range(8):
            ax.add_patch(plt.Rectangle((-h + i * cell, cy - h + j * cell), cell, cell, color="#e2d6bf" if (i + j) % 2 else "#8a6d4b", zorder=2))
    for i, f in enumerate("hgfedcba"):
        ax.text(-h + (i + 0.5) * cell, cy - h - 4, f, ha="center", va="top", fontsize=8, zorder=3)
    ax.add_patch(plt.Rectangle((-45, -45), 90, 90, color="#4a5568", zorder=4)); ax.text(0, -52, "arm base (pan axis at 0,0)", ha="center", va="top", fontsize=9)
    ax.text(0, cy + h + 10, "far side: rank 1 (White, human)", ha="center", fontsize=8)
    ax.text(0, cy - h - 28, "near side: rank 8", ha="center", va="top", fontsize=8)
    ax.scatter([116], [31], s=200, marker="*", color=OV, edgecolor="black", zorder=6)
    ax.annotate("", xy=(116 + (116 - 116) * 0.0, 31 + 90), xytext=(116, 31), arrowprops=dict(arrowstyle="->", color=OV, lw=2), zorder=5)
    ax.text(116 + 14, 31 - 12, "overhead (fixed)\nlens z=392 mm", fontsize=8, color=OV, fontweight="bold", zorder=7)
    for rank, (k, v) in enumerate(best(o)[:3]):
        x, y, z = v["lens"]
        c = DG if rank == 0 else "#a0aec0"
        ax.scatter([x], [y], s=150 if rank == 0 else 60, color=c, edgecolor="black", zorder=6, label=f"diagonal #{rank + 1}: lens ({x:.0f}, {y:.0f}, {z:.0f}), elev {v['elev']:.0f}, J {v['J']:.2f}")
        ax.annotate("", xy=(x + (0 - x) * 0.2, y + (cy - y) * 0.2), xytext=(x, y), arrowprops=dict(arrowstyle="->", color=c, lw=1.8), zorder=5)
        if rank == 0:
            ax.text(x - 20, y + 25, "BEST diagonal", fontsize=9, color=DG, fontweight="bold", ha="right", zorder=7)
    lim = max(560, 4 * cell * 1.6)
    ax.set_xlim(-lim, lim); ax.set_ylim(-150, cy + h + 260); ax.set_aspect("equal")
    ax.set_xlabel("x (mm): robot's LEFT  <-  0  ->  robot's RIGHT (file a side). Seen from above, standing behind the robot"); ax.set_ylabel("y (mm, away from the arm)")
    ax.set_title(f"Top-down plan, {size} mm squares", fontsize=11); ax.legend(loc="lower right", fontsize=7)
    if own:
        fig.tight_layout(); fig.savefig(out); plt.close(fig)
