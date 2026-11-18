#!/usr/bin/env python3
"""The 'all-green' bar: every one of the 64 squares graspable at <= 15 deg tilt (pawn and king), plus carry/tray/clock at the same bar.
Largest all-green square size for each option:  python all_green.py --out results/arm_57mm"""
import argparse
import json
from pathlib import Path

import numpy as np

import chain
import options57 as O
import rail
import reach


def boom_smax(cfg, tau, H=135.0, y0=-280.0, y1=-160.0):
    for s in np.arange(80, 28, -1.0):
        ys = np.arange(y0 - (s - 57) * 4, y1 - (s - 57) * 4 + 1e-9, 10.0)       # keep the same distances to the board edge (edge at -4s)
        st = np.stack([np.zeros_like(ys), ys], -1)
        reach.R_MIN = 80.0
        ok = rail.workable(cfg, s, st, np.full(len(ys), np.pi / 2), tau, -H)
        reach.R_MIN = 0.0
        if ok:
            return float(s)
    return 0.0


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default="results/arm_57mm"); a = ap.parse_args()
    out = Path(a.out); R = {}
    ext = chain.Cfg("extended", du=0.05, df=0.05)
    R["extended_G15"] = O.smax(ext, 15, "G"); R["extended_W15"] = O.smax(ext, 15, "W")
    R["extended_G2"] = O.smax(ext, 2, "G"); R["extended_W2"] = O.smax(ext, 2, "W")
    print({k: v for k, v in R.items()}, flush=True)
    for E in (120, 130, 140, 150):
        cfg = chain.Cfg(f"ag{E}", du=0.05 + E / 2000, df=0.05 + E / 2000)
        R[f"a_E{E}_W15"] = O.smax(cfg, 15, "W"); R[f"a_E{E}_G15"] = O.smax(cfg, 15, "G"); print(E, R[f"a_E{E}_W15"], R[f"a_E{E}_G15"], flush=True)
    for L in (100, 130, 160):
        cfg = chain.Cfg(f"cg{L}", du=0.05, df=0.05, xlink=L / 1000)
        R[f"c_L{L}_W15"] = O.smax(cfg, 15, "W"); print("c", L, R[f"c_L{L}_W15"], flush=True)
    for tau in (2, 15):
        R[f"stations_W{tau}"] = rail.smax_rail(ext, "S", 0, tau)[0]
        R[f"boom135_W{tau}"] = boom_smax(ext, tau)
        R[f"side_rail_W{tau}"] = rail.smax_rail(ext, "B", 400, tau)[0]
        print(tau, R[f"stations_W{tau}"], R[f"boom135_W{tau}"], R[f"side_rail_W{tau}"], flush=True)
    (out / "all_green.json").write_text(json.dumps(R, indent=1))


if __name__ == "__main__":
    main()
