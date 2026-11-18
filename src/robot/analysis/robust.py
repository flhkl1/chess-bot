#!/usr/bin/env python3
"""Minimal long-arm extension that stays all-green at 57 mm under a DESIGN border and a placement/calibration margin.

  python robust.py --border 51 --dd 10 --yaw 1 --out results/arm_long

Design border = the realistic maximum (USCF 2 in = 51 mm). Margin: the pan axis may be off its nominal distance by +-dd mm and the board yawed by +-yaw deg
relative to the arm. A (dU, dF) is accepted when some nominal distance d0 makes the whole board all-green (grasp pawn+king <= 15 deg on 64 squares, carry,
tray + clock at border + 35 mm) for every combination d0 + {-dd, 0, +dd} x yaw {-yaw, 0, +yaw}, with the lowest distance still >= border + 50 mm (housing + margin).
Sweeps dU, dF in 5 mm steps. Writes robust_border<B>.json.
"""
import argparse
import json
from pathlib import Path

import numpy as np

import chain
import options57 as O
import reach

reach.TAUS = [15, 30]
S = 57.0


def robust(cfg, border, dd, yaw, step=1.0):
    gap = border + 50.0
    reach.SIDE_OFFSET = border + 35.0
    ds = np.arange(gap - dd, gap + 160, step)
    name = O.maps_for(cfg); O.set_env(0.0, gap - dd)
    ok = {}
    for y in (-yaw, 0.0, yaw):
        reach.YAW_DEG = y
        pos = reach.family_positions(S, "behind", ds)
        e = reach.evaluate(name, S, pos)
        ok[y] = e["W15"]                                    # no 'free' mask: the lowest distance is handled by d0 - dd >= gap
    reach.YAW_DEG = 0.0
    best = []
    for i, d0 in enumerate(ds):
        if d0 - dd < gap - 1e-9:
            continue
        idx = [int(round((d0 + k * dd - ds[0]) / step)) for k in (-1, 0, 1)]
        if idx[-1] >= len(ds):
            break
        if all(ok[y][j] for y in ok for j in idx):
            best.append(float(d0))
    return best


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--border", type=float, default=51.0); ap.add_argument("--dd", type=float, default=10.0); ap.add_argument("--yaw", type=float, default=1.0)
    ap.add_argument("--lo", type=int, default=100); ap.add_argument("--hi", type=int, default=160); ap.add_argument("--out", default="results/arm_long"); a = ap.parse_args()
    R = []
    for dU in range(a.lo, a.hi + 1, 5):
        for dF in range(a.lo, a.hi + 1, 5):
            cfg = chain.Cfg(f"rb_{dU}_{dF}", du=dU / 1000, df=dF / 1000)
            w = robust(cfg, a.border, a.dd, a.yaw)
            R.append(dict(dU=dU, dF=dF, ok=bool(w), d0_min=min(w) if w else None, d0_max=max(w) if w else None, n_d0=len(w)))
            print(R[-1], flush=True)
            O._cache.pop(cfg, None)
    Path(a.out).mkdir(parents=True, exist_ok=True)
    (Path(a.out) / f"robust_border{int(a.border)}.json").write_text(json.dumps(R, indent=1))


if __name__ == "__main__":
    main()
