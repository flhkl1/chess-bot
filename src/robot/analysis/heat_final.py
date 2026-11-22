#!/usr/bin/env python3
"""Heat maps (the user's style) of the chosen long arm (+140/+150) at 57 mm: border 51 mm at the nominal base distance and at the two worst corners of the
placement margin (+-10 mm distance, +-1 deg board yaw), and border 25 mm.   python heat_final.py --out results/arm_long"""
import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

import chain
import heat_options as H
import rail
import reach

reach.TAUS = [2, 15, 30, 45, 60]
S = 57.0


def tilts(cfg, d, yaw_deg):
    name = H.O.maps_for(cfg); H.O.set_env(0.0)
    Mp = reach.maps(name); h = reach.heights(S); sq = reach.squares(S)
    a = np.deg2rad(yaw_deg); c, s_ = np.cos(a), np.sin(a); sq = sq @ np.array([[c, s_], [-s_, c]])
    st = np.array([[0.0, -(4 * S + d)]]); r, az = rail.polar_yaw(st, np.array([np.pi / 2]), sq)
    pan = np.abs(az) <= reach.PAN_LIM
    out = np.full(64, np.nan)
    for tau in reversed(reach.TAUS):
        good = (reach.ok(Mp[tau], r, h["g_pawn"]) & reach.ok(Mp[tau], r, h["g_king"]) & pan).any(0)
        out[good] = tau
    return out.reshape(8, 8)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default="results/arm_long"); ap.add_argument("--du", type=float, default=140); ap.add_argument("--df", type=float, default=150)
    ap.add_argument("--d0", type=float, default=113.0); a = ap.parse_args()
    cfg = chain.Cfg("final", du=a.du / 1000, df=a.df / 1000)
    cases = [(51, a.d0, 0.0, "nominal"), (51, a.d0 - 10, +1.0, "margin corner: 10 mm too close, board yawed +1 deg"), (51, a.d0 + 10, -1.0, "margin corner: 10 mm too far, board yawed -1 deg"), (25, 85.0, 0.0, "nominal")]
    fig, axs = plt.subplots(2, 2, figsize=(13, 13.5))
    for ax, (b, d, y, lab) in zip(axs.ravel(), cases):
        H.BORDER = float(b); reach.SIDE_OFFSET = b + 35.0
        m = tilts(cfg, d, y)
        cmap, norm = H.panel(ax, m, S, f"border {b} mm, pan axis {d:g} mm from the playing area, {lab}", [(0, -(4 * S + d))])
        ok15 = int(((~np.isnan(m)) & (m <= 15)).sum())
        ax.set_title(f"border {b} mm, pan axis {d:g} mm from the playing area\n{lab}: {ok15}/64 green" + ("  ALL GREEN" if ok15 == 64 else ""), fontsize=9)
    cax = fig.add_axes([0.93, 0.35, 0.015, 0.3])
    cb = fig.colorbar(matplotlib.cm.ScalarMappable(norm=norm, cmap=cmap), cax=cax, ticks=[2.5, 11, 26, 41, 61, 87]); cb.ax.set_yticklabels(["<=2 deg", "<=15", "<=30", "<=45", "<=70", "unreachable"])
    fig.suptitle(f"Long arm +{a.du:g}/+{a.df:g}, 57 mm squares: smallest tilt that grasps pawn AND king (tan = board border)", fontsize=11)
    Path(a.out).mkdir(parents=True, exist_ok=True)
    fig.savefig(Path(a.out) / "fig_heat_final.png", dpi=95, bbox_inches="tight"); plt.close(fig)


if __name__ == "__main__":
    main()
