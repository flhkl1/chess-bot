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
BORDER = 10.0          # board border width, mm (set with --border); the pan axis stays >= layout.near_gap(BORDER) from the playing area


def gap():
    import layout
    return layout.near_gap(BORDER)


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


def best_d(cfg, s, delta=0.0, rmin=0.0, ds=None):
    best = None
    for d in (np.arange(gap(), gap() + 140, 5.0) if ds is None else ds):
        m = square_tilt(cfg, s, [[0, -(4 * s + d)]], [np.pi / 2], delta, rmin)
        key = (int(np.isnan(m).sum()), float(np.nanmax(m)) if (~np.isnan(m)).any() else 99.0)
        if best is None or key < best[0]:
            best = (key, d, m)
    return best[1], best[2]


def panel(ax, m, s, title, base_xy=None):
    b = BORDER
    ax.add_patch(Rectangle((-4 * s - b, -4 * s - b), 8 * s + 2 * b, 8 * s + 2 * b, color="#c9a46a", ec="k", lw=0.8))   # board border
    cmap = ListedColormap(["#2ca02c", "#98df8a", "#ffdd57", "#ff9f40", "#d62728", "#7f7f7f"])
    norm = BoundaryNorm([0, 5, 17, 35, 47, 75, 100], cmap.N)
    img = np.where(np.isnan(m), 90, m)
    for f in range(8):
        for r_ in range(8):
            ax.add_patch(Rectangle(((f - 4) * s, (r_ - 4) * s), s, s, color=cmap(norm(img[r_, f])), ec="k", lw=0.5))
            ax.text((f - 3.5) * s, (r_ - 3.5) * s, "-" if np.isnan(m[r_, f]) else f"{int(m[r_, f])}", ha="center", va="center", fontsize=7)
    for b in (base_xy or []):
        ax.plot(*b, "k^", ms=10)
    ax.set_xlim(-330, 330); ax.set_ylim(-430, 330); ax.set_aspect("equal")
    ok15 = int(((~np.isnan(m)) & (m <= 15)).sum()); ax.set_title(f"{title}\n{int((~np.isnan(m)).sum())}/64 reachable, {ok15}/64 green (<= 15 deg)" + ("  ALL GREEN" if ok15 == 64 else ""), fontsize=9)
    return cmap, norm


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default="results/arm_57mm"); a = ap.parse_args()
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    ext = chain.Cfg("extended", du=0.05, df=0.05)
    cases = []
    d, m = best_d(ext, S); cases.append(("today: Extended +50/+50", m, [(0, -(4 * S + d))]))
    for E, nm in ((130, "a: links stock +115/link (E=130)"), (150, "a: links stock +125/link (E=150)")):
        cfg = chain.Cfg(f"a{E}", du=0.05 + E / 2000, df=0.05 + E / 2000)
        d, m = best_d(cfg, S); cases.append((nm, m, [(0, -(4 * S + d))]))
    cfg = chain.Cfg("c130", du=0.05, df=0.05, xlink=0.13)
    d, m = best_d(cfg, S); cases.append(("c: extra joint + 130 mm link", m, [(0, -(4 * S + d))]))
    xs = np.arange(-300, 301, 10.0); stn = [[x, -(4 * S + gap())] for x in xs]
    cases.append(("b: lateral rail +-300 mm", square_tilt(ext, S, stn, [np.pi / 2] * len(stn)), [(-300, -(4 * S + gap())), (300, -(4 * S + gap()))]))
    ys = np.arange(-400, 401, 10.0); stn = [[-(4 * S + gap()), y] for y in ys]
    cases.append(("b: depth rail BESIDE the board +-400 mm", square_tilt(ext, S, stn, [0.0] * len(stn)), [(-(4 * S + gap()), -400), (-(4 * S + gap()), 400)]))
    ys = np.arange(-280, -159, 10.0); stn = [[0, y] for y in ys]
    cases.append(("b: boom rail over the board, 135 mm high, 120 mm travel", square_tilt(ext, S, stn, [np.pi / 2] * len(stn), delta=-135.0, rmin=80.0), [(0, -280), (0, -160)]))
    st = [[0, -(4 * S + gap() + 10)], [0, 4 * S + gap() + 10]]
    cases.append(("f: two stations (near + far), Extended", square_tilt(ext, S, st, [np.pi / 2, -np.pi / 2]), [tuple(p) for p in st]))
    fig, axs = plt.subplots(3, 3, figsize=(15, 16))
    for ax, (nm, m, base) in zip(axs.ravel()[:-1], cases):
        cmap, norm = panel(ax, m, S, nm, base)
    cax = axs.ravel()[-1]
    cax.set_position([0.70, 0.08, 0.025, 0.2])
    cb = fig.colorbar(matplotlib.cm.ScalarMappable(norm=norm, cmap=cmap), cax=cax, ticks=[2.5, 11, 26, 41, 61, 87])
    cb.ax.set_yticklabels(["<=2 deg (vertical)", "<=15", "<=30", "<=45", "<=70", "unreachable"])
    fig.suptitle("57 mm squares: smallest gripper tilt that grasps pawn AND king on each square. Bar: every square green (<= 15 deg)", fontsize=12)
    fig.savefig(out / "fig_heat_options.png", dpi=95); plt.close(fig)
    (out / "heat_options.json").write_text(json.dumps([dict(label=n, tilt=np.where(np.isnan(m), -1, m).tolist()) for n, m, _ in cases]))


def chosen_main(out):
    """Heat maps of the chosen point and its neighbours: short (stock), Extended, fallback (<= 30 deg) and long (all green)."""
    out = Path(out)
    cases = []
    for nm, du, df in (("short = stock (default)", 0, 0), ("Extended +50/+50 (planned before)", 50, 50), ("long125: +125/+125 (borders <= 32 mm)", 125, 125), ("LONG: +150/+150 (all green, borders up to 85 mm)", 150, 150)):
        cfg = chain.Cfg(f"ch_{du}_{df}", du=du / 1000, df=df / 1000)
        d, m = best_d(cfg, S)
        cases.append((f"{nm}, base {d:.0f} mm from the board", m, [(0, -(4 * S + d))]))
    fig, axs = plt.subplots(2, 2, figsize=(13, 13))
    for ax, (nm, m, base) in zip(axs.ravel(), cases):
        cmap, norm = panel(ax, m, S, nm, base)
    cax = fig.add_axes([0.93, 0.35, 0.015, 0.3])
    cb = fig.colorbar(matplotlib.cm.ScalarMappable(norm=norm, cmap=cmap), cax=cax, ticks=[2.5, 11, 26, 41, 61, 87])
    cb.ax.set_yticklabels(["<=2 deg (vertical)", "<=15", "<=30", "<=45", "<=70", "unreachable"])
    fig.suptitle(f"57 mm squares, board border {BORDER:g} mm (tan), pan axis >= {gap():g} mm from the playing area: smallest tilt that grasps pawn AND king (all green = every square <= 15 deg)", fontsize=10)
    fig.savefig(out / f"fig_heat_chosen_border{int(BORDER)}.png", dpi=95, bbox_inches="tight"); plt.close(fig)


if __name__ == "__main__":
    import sys as _s
    if "--chosen" in _s.argv:
        _s.argv.remove("--chosen"); ap = argparse.ArgumentParser(); ap.add_argument("--out", default="results/arm_57mm"); ap.add_argument("--border", type=float, default=10.0); a_ = ap.parse_args(); BORDER = a_.border; chosen_main(a_.out)
    else:
        main()
