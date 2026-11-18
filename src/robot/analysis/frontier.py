#!/usr/bin/env python3
"""All-green frontier of link-length changes only: sweep the upper-arm extension dU and the forearm extension dF (mm beyond the STOCK links, independent).

  python frontier.py --out results/arm_57mm

For each (dU, dF): best mid-side base distance d (pan axis to the playing area, >= 60 mm), 57 mm squares, criteria of reach.py:
W15 = grasp pawn + king on all 64 squares at <= 15 deg tilt (ALL GREEN) + carry a pawn over a king (<= 30 deg) + tray and clock on two sides;
W30 = the same with <= 30 deg grasp tilt (fallback). Also the largest all-green square size smax15. Output frontier.json.
"""
import argparse
import json
from pathlib import Path

import numpy as np

import chain
import options57 as O
import reach

reach.TAUS = [15, 30]


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default="results/arm_57mm"); ap.add_argument("--step", type=int, default=25); ap.add_argument("--max", type=int, default=300); ap.add_argument("--border", type=float, default=10.0, help="board border width, mm (playing area edge to board edge)")
    a = ap.parse_args()
    dm = a.border + 50.0                 # pan axis to the playing area: border + 40 mm housing radius + 10 mm margin
    reach.SIDE_OFFSET = a.border + 35.0  # tray / clock centres 35 mm beyond the board edge
    grid = list(range(0, a.max + 1, a.step)); R = []
    for dU in grid:
        for dF in grid:
            cfg = chain.Cfg(f"fr_{dU}_{dF}", du=dU / 1000, df=dF / 1000)
            ok15, w15 = O.best_at(cfg, 57.0, 0.0, dm, "W", 15)
            ok30, w30 = O.best_at(cfg, 57.0, 0.0, dm, "W", 30)
            g15, _ = O.best_at(cfg, 57.0, 0.0, dm, "G", 15)
            s15 = O.smax(cfg, 15, "W", 0.0, dm)
            s30 = O.smax(cfg, 30, "W", 0.0, dm)
            R.append(dict(dU=dU, dF=dF, W15_57=bool(ok15), d_window_15=w15, G15_57=bool(g15), W30_57=bool(ok30), d_window_30=w30, smax15=s15, smax30=s30))
            print(R[-1], flush=True)
            O._cache.pop(cfg, None)
    Path(a.out).mkdir(parents=True, exist_ok=True)
    (Path(a.out) / ("frontier.json" if a.border == 10.0 else f"frontier_border{int(a.border)}.json")).write_text(json.dumps(R, indent=1))


if __name__ == "__main__":
    main()
