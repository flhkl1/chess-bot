"""Milestone figures: fixed-camera quality per square, and what the wrist can reach and see. python -m ik_chess.perception.coverage_maps --lib lib.npz --out DIR"""
from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from .probe_planner import Library, ObsModel, ProbePlanner  # noqa: E402
from .rig import SQ, Rig  # noqa: E402
from .visibility import view_stats  # noqa: E402


def grid(ax, v, title, cmap, vmin=None, vmax=None, fmt="{:.0f}", label=""):
    M = np.asarray(v, float).reshape(8, 8)[::-1]            # rank 8 on top, file a on the left
    im = ax.imshow(M, cmap=cmap, vmin=vmin, vmax=vmax)
    for r in range(8):
        for f in range(8):
            ax.text(f, r, fmt.format(M[r, f]), ha="center", va="center", fontsize=7, color="white" if im.norm(M[r, f]) < 0.5 else "black")
    ax.set_xticks(range(8)); ax.set_xticklabels(list("abcdefgh")); ax.set_yticks(range(8)); ax.set_yticklabels(list("87654321"))
    ax.set_title(title, fontsize=9); plt.colorbar(im, ax=ax, fraction=0.046, label=label)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--lib", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    rig = Rig.load()
    st = {n: view_stats(rig, n) for n in rig.cams}
    fig, ax = plt.subplots(2, 3, figsize=(13, 8))
    for r, n in enumerate(st):
        grid(ax[r, 0], st[n]["px_sq"], f"{n}: pixels per square", "viridis", fmt="{:.0f}", label="px")
        grid(ax[r, 1], st[n]["elev_deg"], f"{n}: viewing elevation (deg)", "plasma", 0, 90, label="deg")
        grid(ax[r, 2], 100 * st[n]["vis"], f"{n}: expected visible % (neighbours unknown, any class)", "RdYlGn", 0, 100, label="%")
    fig.suptitle("Fixed cameras, calibrated rig (rank 8 top, robot at the rank-8 side)", fontsize=11)
    fig.tight_layout(); fig.savefig(out / "1_fixed_cameras.png", dpi=110); plt.close(fig)
    both = 1 - (1 - st["overhead"]["vis"]) * (1 - st["diagonal"]["vis"])
    lib = Library.load(a.lib)
    obs = ObsModel()
    pl = ProbePlanner(rig, lib.prune(per_square=5, max_size=300), obs)
    pl.update_visibility(np.full((64, 13), 1 / 13), n_boards=6)
    L = pl.lib
    eta = obs.eta(L.px, L.el)
    ok = (L.vis > 0.5) & (L.px >= 40)
    bestpx = np.where(ok, L.px, 0).max(0)
    best_eta = np.where(ok, eta, 1).min(0)
    n_ok = ok.sum(0)
    full = lib.px >= 40
    good = (L.px >= 80) & (L.el >= 30) & (L.vis > 0.5)
    fig, ax = plt.subplots(2, 3, figsize=(13, 8))
    grid(ax[0, 0], full.sum(0), f"poses seeing the square at >= 40 px (of {len(lib.q)} feasible)", "viridis", fmt="{:.0f}", label="poses")
    grid(ax[0, 1], good.sum(0), "poses with px>=80, elev>=30, expected-visible>0.5 (pruned lib)", "viridis", fmt="{:.0f}", label="poses")
    grid(ax[0, 2], 100 * best_eta, "best modelled wrist error % (assumed model)", "RdYlGn_r", 0, 10, fmt="{:.1f}", label="%")
    grid(ax[1, 0], 100 * both, "two fixed cameras: P(at least one sees it) %", "RdYlGn", 0, 100, label="%")
    axp = ax[1, 1]
    sub = np.random.default_rng(0).choice(len(lib.q), min(4000, len(lib.q)), replace=False)
    c = lib.T[sub, :3, 3] * 1000
    sc = axp.scatter(c[:, 0], c[:, 1], c=c[:, 2], s=3, cmap="viridis")
    plt.colorbar(sc, ax=axp, fraction=0.046, label="camera height mm")
    cs = rig.centres
    for i in (0, 7, 56, 63):
        axp.annotate(SQ[i], cs[i, :2], color="r", fontsize=8)
    bc = np.array([rig.bm.corners_mm[k][:2] for k in ("a1", "h1", "h8", "a8", "a1")])
    axp.plot(bc[:, 0], bc[:, 1], "r-", lw=1); axp.plot([0], [0], "k^")
    axp.set_aspect("equal"); axp.set_title("wrist camera positions (top view, base = triangle)", fontsize=9)
    ax[1, 2].hist(np.degrees(lib.el[full]), bins=1) if False else ax[1, 2].hist(lib.el[full], bins=30, color="tab:blue")
    ax[1, 2].set_title("viewing elevation of (pose, square) pairs", fontsize=9); ax[1, 2].set_xlabel("deg")
    fig.tight_layout(); fig.savefig(out / "2_wrist_reach.png", dpi=110); plt.close(fig)
    print("squares never seen >=40px:", [SQ[i] for i in np.flatnonzero(full.sum(0) == 0)], "| fixed-pair coverage < 90%:", [SQ[i] for i in np.flatnonzero(both < 0.9)])


if __name__ == "__main__":
    main()
