"""Figures for the structural verification deck (results/structural/figs/*.png), from the FE npz/JSON, hand beams, TCP budget and stability results."""
from __future__ import annotations

import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from common import RESULTS, SCRATCH

FIG = RESULTS / "figs"; FIG.mkdir(parents=True, exist_ok=True)
plt.rcParams.update({"font.size": 11, "axes.spines.top": False, "axes.spines.right": False})


def raster(cen, val, axes, pitch=1.5):
    a, b = cen[:, axes[0]], cen[:, axes[1]]
    ia = ((a - a.min()) / pitch).astype(int); ib = ((b - b.min()) / pitch).astype(int)
    G = np.full((ia.max() + 1, ib.max() + 1), np.nan)
    order = np.argsort(val)
    G[ia[order], ib[order]] = val[order]          # max wins (sorted ascending, last write is the largest)
    return G.T, (a.min(), a.max(), b.min(), b.max())


def stress_maps(npz, title, cases, out, key="p1", label="max principal stress in the shell (MPa)", vmax=None):
    d = np.load(npz); cen = d["cen"]; names = list(d["names"])
    fig, axs = plt.subplots(2 * len(cases), 1, figsize=(15, 4.2 * len(cases)), constrained_layout=True)
    for r, n in enumerate(cases):
        v = d[key][names.index(n)]
        for k, (ax, axes, nm) in enumerate(zip(axs[2 * r:2 * r + 2], ((0, 1), (0, 2)), ("top view (x-y, max over z)", "side view (x-z, max over y)"))):
            G, ext = raster(cen, v, axes)
            im = ax.imshow(G, origin="lower", extent=ext, cmap="inferno", vmin=0, vmax=vmax or np.nanpercentile(v, 99.8), aspect="equal", interpolation="nearest")
            ax.set_title(f"{n}: {nm}", fontsize=10); ax.set_xlabel("print x (mm)")
            fig.colorbar(im, ax=ax, shrink=0.8, label=label if k == 0 else "")
    fig.suptitle(title, fontsize=13); fig.savefig(out, dpi=80); plt.close(fig)


if __name__ == "__main__":
    import glob
    for f in sorted(glob.glob(str(SCRATCH / "fields_*v15*PLA.npz"))):
        nm = Path(f).stem.replace("fields_", "")
        stress_maps(f, nm, ["static_far_spring", "stall_down", "stall_push_in"], FIG / f"stress_{nm}.png")
        print("wrote", nm)


def tcp_fig(ext_tag="140_150"):
    d = json.load(open(RESULTS / f"tcp_budget_ext{ext_tag}.json")); rows = [r for r in d["rows"] if r.get("reachable")]
    fig, axs = plt.subplots(1, 4, figsize=(20, 6.2), constrained_layout=True)
    def grid(key, kind):
        G = np.full((8, 8), np.nan)
        for r in rows:
            if r["kind"] == kind:
                G[r["sq"][1], r["sq"][0]] = r[key]
        return G
    for ax, (key, kind, ttl, cmap, lab) in zip(axs, (("backlash_sum_mm", "grasp", "TCP error from +-0.5 deg backlash (all 4 joints, worst-case sum), grasp pose", "viridis", "mm"),
                                                  ("link_compliance_mm", "grasp", "Link sag (hand beams, 60 g king, spring on), grasp pose", "viridis", "mm"),
                                                  ("tau_lift", "grasp", "Shoulder servo torque at the grasp pose (spring on)", "RdBu", "N.m"),
                                                  ("tau_elbow", "grasp", "Elbow servo torque at the grasp pose", "RdBu", "N.m"))):
        G = grid(key, kind); vm = np.nanmax(np.abs(G)) if "tau" in key else None
        im = ax.imshow(G, origin="lower", cmap=cmap, vmin=(-vm if vm else None), vmax=(vm if vm else None)); ax.set_title(__import__("textwrap").fill(ttl, 38), fontsize=10)
        ax.set_xlabel("file (a=0 ... h=7)"); ax.set_ylabel("rank (0 = nearest the robot)")
        for (j, i), v in np.ndenumerate(G):
            if np.isfinite(v):
                ax.text(i, j, f"{v:.1f}" if "mm" in lab else f"{v:+.2f}", ha="center", va="center", fontsize=7, color="w" if cmap == "viridis" else "k")
        fig.colorbar(im, ax=ax, shrink=0.8, label=lab)
    fig.suptitle("TCP error budget and gear-lash side over the 8x8 board (57 mm squares, +140/+150 arm, pan axis 70 mm from the board)", fontsize=12)
    fig.savefig(FIG / "tcp_budget.png", dpi=75); plt.close(fig)


def spring_fig():
    s = json.load(open(RESULTS / "spring_signfix.json"))["variants"]; sw = json.load(open(RESULTS / "spring_d_sweep.json"))
    fig, axs = plt.subplots(1, 2, figsize=(15, 5), constrained_layout=True)
    ax = axs[0]
    for L0 in sorted({v["L0"] for v in s}, reverse=True):
        vs = [v for v in s if abs(v["L0"] - L0) < 1e-6]
    labels = [f"L0={v['L0']:.0f}\nF0={v['F0']:.0f}" for v in s]
    x = np.arange(len(s)); ax.bar(x, [v["tau_max"] for v in s], color="#d95f02", label="max (most positive)"); ax.bar(x, [v["tau_min"] for v in s], color="#1b9e77", label="min (most negative)")
    ax.axhline(0, color="k", lw=.8); ax.axhline(0.15, color="gray", ls="--"); ax.axhline(-0.15, color="gray", ls="--")
    ax.set_xticks(x); ax.set_xticklabels(labels, fontsize=6, rotation=90); ax.set_ylabel("shoulder servo torque over the 128 poses (N.m)")
    ax.set_title("Spring variants at d = 70 mm (L0 = free length mm, F0 = pretension N):\npreload only drives the net torque towards zero", fontsize=10); ax.legend()
    ax = axs[1]; ds = sorted(sw, key=float); base = s[0]
    vals = [(70.0, base["tau_min"], base["tau_max"], base["n_pos"])] + [(float(k), sw[k]["tau_min"], sw[k]["tau_max"], sw[k]["n_pos"]) for k in ds]
    ax.plot([v[0] for v in vals], [v[1] for v in vals], "o-", c="#1b9e77", label="min torque"); ax.plot([v[0] for v in vals], [v[2] for v in vals], "o-", c="#d95f02", label="max torque")
    ax.axhline(0, color="k", lw=.8)
    for v in vals:
        ax.annotate(f"{v[3]} poses > 0", (v[0], v[2]), textcoords="offset points", xytext=(0, 8), ha="center", fontsize=9)
    ax.set_xlabel("pan axis distance from the board edge d (mm)"); ax.set_ylabel("shoulder servo torque (N.m)"); ax.legend()
    ax.set_title("Base distance d from the board edge (spring unchanged):\nd >= 100 mm makes the torque one-sided at all 128 poses", fontsize=10)
    fig.savefig(FIG / "spring_signfix.png", dpi=75); plt.close(fig)


if __name__ == "__main__":
    tcp_fig(); spring_fig()
