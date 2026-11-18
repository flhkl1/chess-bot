#!/usr/bin/env python3
"""Top-down heat maps of a 57 mm board for each option (same style as results/arm_choice fig_heat_topdown.png).

  python heat_options.py --out results/arm_57mm

Number in each square = smallest gripper tilt (deg from vertical) that grasps both a pawn (mid-height) and a king (65% height) there,
'-' = unreachable (or outside the pan range). Base mid-side, pan axis d mm from the playing area; d is the one that minimises the unreachable
squares then the worst tilt. Stations / rail: each square uses the best base position.
"""
import argparse
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import BoundaryNorm, ListedColormap
from matplotlib.patches import Rectangle

sys.path.insert(0, str(Path(__file__).resolve().parent))
import chain  # noqa: E402
import options57 as O  # noqa: E402
import rail  # noqa: E402
import reach  # noqa: E402

S = 57.0
TAUS = reach.TAUS


def square_tilt(cfg, s, stations, yaws, delta=0.0, rmin=0.0):
    name = O.maps_for(cfg); O.set_env(delta)
    Mp = reach.maps(name); h = reach.heights(s); sq = reach.squares(s)
    r, az = rail.polar_yaw(np.asarray(stations, float), np.asarray(yaws, float), sq)
    pan = (np.abs(az) <= reach.PAN_LIM) & (r >= rmin)
    out = np.full(64, np.nan)
    for tau in reversed(TAUS):
        good = (reach.ok(Mp[tau], r, h["g_pawn"]) & reach.ok(Mp[tau], r, h["g_king"]) & pan).any(0)
        out[good] = tau
    return out.reshape(8, 8)


def best_d(cfg, s, delta=0.0, rmin=0.0, ds=np.arange(30, 200, 5.0)):
    best = None
    for d in ds:
        m = square_tilt(cfg, s, [[0, -(4 * s + d)]], [np.pi / 2], delta, rmin)
        key = (int(np.isnan(m).sum()), float(np.nanmax(m)) if (~np.isnan(m)).any() else 99.0)
        if best is None or key < best[0]:
            best = (key, d, m)
    return best[1], best[2]


def panel(ax, m, s, title, base_xy=None):
    cmap = ListedColormap(["#2ca02c", "#98df8a", "#ffdd57", "#ff9f40", "#d62728", "#7f7f7f"])
    norm = BoundaryNorm([0, 5, 17, 35, 47, 75, 100], cmap.N)
    img = np.where(np.isnan(m), 90, m)
    for f in range(8):
        for r_ in range(8):
            ax.add_patch(Rectangle(((f - 4) * s, (r_ - 4) * s), s, s, color=cmap(norm(img[r_, f])), ec="k", lw=0.5))
            ax.text((f - 3.5) * s, (r_ - 3.5) * s, "-" if np.isnan(m[r_, f]) else f"{int(m[r_, f])}", ha="center", va="center", fontsize=7)
    for b in (base_xy or []):
        ax.plot(*b, "k^", ms=10)
    ax.set_xlim(-330, 330); ax.set_ylim(-420, 330); ax.set_aspect("equal")
    ax.set_title(f"{title}: {int((~np.isnan(m)).sum())}/64", fontsize=9)
    return cmap, norm


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default="results/arm_57mm"); a = ap.parse_args()
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    ext = chain.Cfg("extended", du=0.05, df=0.05)
    cases = []
    d, m = best_d(ext, S); cases.append(("today: Extended +50/+50", m, [(0, -(4 * S + d))]))
    for E, nm in ((100, "a: links +100 beyond extended"), (125, "a: links +125 beyond extended")):
        cfg = chain.Cfg(f"a{E}", du=0.05 + E / 2000, df=0.05 + E / 2000)
        d, m = best_d(cfg, S); cases.append((nm, m, [(0, -(4 * S + d))]))
    cfg = chain.Cfg("c100", du=0.05, df=0.05, xlink=0.1)
    d, m = best_d(cfg, S); cases.append(("c: extra joint + 100 mm link", m, [(0, -(4 * S + d))]))
    cfg = chain.Cfg("e80", du=0.05, df=0.05, dtool=0.08)
    d, m = best_d(cfg, S); cases.append(("e: +80 mm tool", m, [(0, -(4 * S + d))]))
    # b: rail along the near side, +-300 mm
    xs = np.arange(-300, 301, 10.0); stn = [[x, -(4 * S + 60)] for x in xs]
    cases.append(("b: rail +-300 mm (near side)", square_tilt(ext, S, stn, [np.pi / 2] * len(stn)), [(-300, -(4 * S + 60)), (300, -(4 * S + 60))]))
    # d2: 135 mm riser, pan axis overhanging 40 mm, min radius 80 mm
    d, m = best_d(ext, S, delta=-135.0, rmin=80.0, ds=np.arange(-60, 100, 5.0)); cases.append(("d: 135 mm riser, base overhang (r>=80)", m, [(0, -(4 * S + d))]))
    # f: two stations
    st = [[0, -(4 * S + 70)], [0, 4 * S + 70]]
    cases.append(("f: two stations (near + far)", square_tilt(ext, S, st, [np.pi / 2, -np.pi / 2]), [tuple(p) for p in st]))
    fig, axs = plt.subplots(2, 4, figsize=(19, 11))
    for ax, (nm, m, base) in zip(axs.ravel(), cases):
        cmap, norm = panel(ax, m, S, nm, base)
    axs.ravel()[-1].axis("off")
    cb = fig.colorbar(matplotlib.cm.ScalarMappable(norm=norm, cmap=cmap), ax=axs.ravel()[-1], ticks=[2.5, 11, 26, 41, 61, 87], shrink=0.8, location="left")
    cb.ax.set_yticklabels(["<=2 deg (vertical)", "<=15", "<=30", "<=45", "<=70", "unreachable"])
    fig.suptitle("57 mm squares: smallest gripper tilt that grasps pawn AND king on each square (squares reachable / 64 in the title)", fontsize=12)
    fig.savefig(out / "fig_heat_options.png", dpi=95); plt.close(fig)
    (out / "heat_options.json").write_text(json.dumps([dict(label=n, tilt=np.where(np.isnan(m), -1, m).tolist()) for n, m, _ in cases]))


if __name__ == "__main__":
    main()
