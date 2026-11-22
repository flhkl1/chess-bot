#!/usr/bin/env python3
"""Depth rails for 57 mm boards: how much travel does the base need so the extended arm (today's links) works?

  python gantry.py --out results/arm_57mm

Three layouts, all with the Extended arm (+50/+50), 57 mm squares, base facing the board centre line, tilt allowance tau, criteria as in reach.py
(grasp pawn+king on all 64 squares, carry a pawn over a king, tray + clock on two of the four sides):
  side   Option 1: the arm sits BESIDE the board (pan axis d_side mm outside the left edge) on a rail parallel to the files (depth), facing +x.
  behind Option 2a: a depth rail behind White's edge, on the table (no riser): the base can approach the board only down to D_MIN = 60 mm.
  boom   Option 2b: the same depth rail but raised on a boom/bridge at height H over the table so the base can travel OVER the playing area
         (pan axis anywhere over the board; H must clear the king: board 23.5 + king 95 + margin). Minimum target radius 80 mm
         (nothing can be reached right under the base).
For each layout we scan the rail interval [y0, y1] (stations every 10 mm) and report the shortest interval that makes 57 mm workable.
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import chain  # noqa: E402
import options57 as O  # noqa: E402
import rail  # noqa: E402
import reach  # noqa: E402

S = 57.0


def stations_side(y0, y1, d):
    ys = np.arange(y0, y1 + 1e-9, 10.0)
    return np.stack([np.full_like(ys, -(4 * S + d)), ys], -1), np.zeros(len(ys))           # base faces +x


def stations_depth(y0, y1, x=0.0):
    ys = np.arange(y0, y1 + 1e-9, 10.0)
    return np.stack([np.full_like(ys, x), ys], -1), np.full(len(ys), np.pi / 2)             # base faces +y


def feasible(cfg, st, yaw, tau, delta, rmin):
    reach.R_MIN = rmin
    try:
        return rail.workable(cfg, S, st, yaw, tau, delta)
    finally:
        reach.R_MIN = 0.0


def shortest(cfg, kind, tau, delta=0.0, rmin=0.0, d=70.0, ylo=-420.0, yhi=420.0):
    """Shortest interval [y0, y1] (multiples of 10 mm) that works; (travel, y0, y1) or None."""
    best = None
    cuts = np.arange(ylo, yhi + 1e-9, 10.0)
    # full range first: if even that fails, no rail of this kind works
    mk = (lambda a, b: stations_side(a, b, d)) if kind == "side" else (lambda a, b: stations_depth(a, b))
    if not feasible(cfg, *mk(ylo, yhi), tau, delta, rmin):
        return None
    for L in np.arange(0, yhi - ylo + 1e-9, 10.0):
        for y0 in cuts[cuts + L <= yhi + 1e-9]:
            if feasible(cfg, *mk(y0, y0 + L), tau, delta, rmin):
                return float(L), float(y0), float(y0 + L)
    return None


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default="results/arm_57mm"); a = ap.parse_args()
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    ext = chain.Cfg("extended", du=0.05, df=0.05)
    R = []
    for tau in (15, 30, 45):
        for kind, H, ylo, yhi in (("side", 0, -420, 420), ("behind", 0, -420, -(4 * S + reach.D_MIN)), ("boom", 135, -420, 4 * S), ("boom", 150, -420, 4 * S), ("boom", 170, -420, 4 * S)):
            if kind == "behind":
                # the base must stay >= D_MIN from the playing area: stations y <= -(4S+60); the rail starts as far back as 420 behind that
                st_kind = "depth"
                res = None
                ys_hi = -(4 * S + reach.D_MIN)
                res = shortest_behind(ext, tau, ys_hi)
            else:
                res = shortest(ext, "side" if kind == "side" else "depth", tau, delta=-float(H), rmin=80.0 if H else 0.0, ylo=float(ylo), yhi=float(yhi))
            R.append(dict(kind=kind, H=H, tau=tau, travel_mm=None if res is None else res[0], y0=None if res is None else res[1], y1=None if res is None else res[2]))
            print(R[-1], flush=True)
    (out / "gantry.json").write_text(json.dumps(R, indent=1))


def shortest_behind(cfg, tau, ys_hi):
    # all stations behind D_MIN: just test the whole feasible rail (closest approach is the best case)
    st, yaw = stations_depth(ys_hi - 420.0, ys_hi)
    return (0.0, ys_hi, ys_hi) if feasible(cfg, st, yaw, tau, 0.0, 0.0) else None


if __name__ == "__main__":
    main()
