#!/usr/bin/env python3
"""MuJoCo collision check for a base that can stand at several stations (boom rail over the board, or two stations).

  python collide_stations.py --arm extended --square 57 --riser 150 --stations 52 32 12 -8 -28 -38 --tau 30 --tag _boom150

Station = d, the pan-axis distance behind the board's near edge (mm, negative = over the playing area), base facing +y at height `riser`.
Each square takes the smallest tilt (<= tau) at which some station gives a collision-free pose; the base plate and links are checked
against all pieces (start position and a fully occupied random board)."""
import argparse
import json
from pathlib import Path

import numpy as np

import collide


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--arm", required=True); ap.add_argument("--square", type=float, default=57.0)
    ap.add_argument("--riser", type=float, default=0.0); ap.add_argument("--stations", type=float, nargs="+", required=True)
    ap.add_argument("--tau", type=float, default=30.0); ap.add_argument("--tag", default=""); ap.add_argument("--out", default="results/arm_57mm")
    a = ap.parse_args()
    R = {}
    for scen in ("start", "crowd"):
        best = np.full((8, 8), np.nan)
        for d in a.stations:
            res, _ = collide.run(a.arm, a.square, d, a.tau, scen, riser=a.riser)
            best = np.where(np.isnan(best), res, np.where(np.isnan(res), best, np.minimum(best, res)))
            print(scen, "d", d, "free so far", float((~np.isnan(best)).mean()), flush=True)
        R[scen] = dict(min_tilt=np.where(np.isnan(best), -1, best).tolist(), free_fraction=float((~np.isnan(best)).mean()))
    Path(a.out).mkdir(parents=True, exist_ok=True)
    (Path(a.out) / f"collide_{a.arm}_{int(a.square)}{a.tag}.json").write_text(json.dumps(R))


if __name__ == "__main__":
    main()
