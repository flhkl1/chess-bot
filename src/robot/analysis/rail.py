#!/usr/bin/env python3
"""Options (b) linear rail and (f) two stations: largest workable square size when the base can move.

  python rail.py --out results/arm_57mm

Each target (square at pawn/king grasp height, carrying heights over all squares, tray/clock sides) just needs SOME base position on the rail
(or one of the stations) from which it is reachable; this is optimistic because it ignores the time to move and the rail's own footprint.
Rail A: along the near side of the board (travel +-T mm, pan axis d mm from the playing area, arm faces away from the rail).
Rail B: along a lateral side, parallel to the files (the base slides in the depth direction).
Stations: near-side centre and far-side centre (a second mount point, or a second arm with a hand-off at the centre ranks).
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import options57 as O  # noqa: E402
import reach  # noqa: E402
import chain  # noqa: E402


def polar_yaw(pos, yaw, pts):
    d = pts[None] - pos[:, None]
    r = np.hypot(d[..., 0], d[..., 1])
    az = np.arctan2(d[..., 1], d[..., 0]) - yaw[:, None]
    return r, (az + np.pi) % (2 * np.pi) - np.pi


def workable(cfg, s, stations, yaws, tau=30, delta=0.0, need_tray=True):
    name = O.maps_for(cfg); O.set_env(delta)
    Mp = reach.maps(name); h = reach.heights(s); sq = reach.squares(s)
    r, az = polar_yaw(stations, yaws, sq)
    pan = (np.abs(az) <= reach.PAN_LIM) & (r >= reach.R_MIN)
    def per_square(tilt, z):
        return (reach.ok(Mp[tilt], r, z) & pan).any(0)            # any station reaches each square
    g = per_square(tau, h["g_pawn"]).all() and per_square(tau, h["g_king"]).all()
    tt = max(tau, 30)
    t = per_square(tt, h["zt_small"]).all()
    half = 4 * s + reach.SIDE_OFFSET
    sides = np.array([[0, -half], [0, half], [-half, 0], [half, 0]], float)
    rs, azs = polar_yaw(stations, yaws, sides)
    sg = (reach.ok(Mp[max(tau, 15)], rs, reach.Z_TRAY) & (np.abs(azs) <= reach.PAN_LIM) & (rs >= reach.R_MIN)).any(0)
    return bool(g and t and (sg.sum() >= 2 or not need_tray))


def smax_rail(cfg, kind, T, tau=30, d_list=(60, 70, 80, 90, 100, 120), need_tray=True):
    for s in np.arange(80, 28, -1.0):
        for d in d_list:
            if kind == "A":     # rail along the near side
                xs = np.arange(-T, T + 1e-9, 10.0)
                st = np.stack([xs, np.full_like(xs, -(4 * s + d))], -1); yaws = np.full(len(xs), np.pi / 2)
            elif kind == "B":   # rail along the left side, base faces +x
                ys = np.arange(-T, T + 1e-9, 10.0)
                st = np.stack([np.full_like(ys, -(4 * s + d)), ys], -1); yaws = np.zeros(len(ys))
            else:               # two stations: near and far side centres
                st = np.array([[0, -(4 * s + d)], [0, 4 * s + d]], float); yaws = np.array([np.pi / 2, -np.pi / 2])
            if workable(cfg, s, st, yaws, tau, need_tray=need_tray):
                return float(s), float(d)
    return 0.0, None


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default="results/arm_57mm"); a = ap.parse_args()
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    R = []
    for arm_name, cfg in (("stock", chain.Cfg("stock")), ("extended", chain.Cfg("extended", du=0.05, df=0.05))):
        for kind in ("A", "B"):
            for T in (0, 100, 200, 300, 400):
                for tau in (30, 45):
                    s, d = smax_rail(cfg, kind, T, tau)
                    R.append(dict(arm=arm_name, kind=kind, T=T, tau=tau, smax=s, d=d)); print(R[-1], flush=True)
        for tau in (30, 45):
            s, d = smax_rail(cfg, "S", 0, tau)
            R.append(dict(arm=arm_name, kind="stations", T=None, tau=tau, smax=s, d=d)); print(R[-1], flush=True)
    (out / "rail.json").write_text(json.dumps(R, indent=1))


if __name__ == "__main__":
    main()
