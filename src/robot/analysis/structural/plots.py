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
