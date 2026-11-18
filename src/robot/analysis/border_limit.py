#!/usr/bin/env python3
"""Largest board border for which a given (dU, dF) is all-green at 57 mm (pan axis >= border + 50 mm from the playing area, tray/clock >= border + 35 mm out).
  python src/robot/analysis/border_limit.py --out results/arm_long"""
import argparse, json
from pathlib import Path
import numpy as np
import chain, options57 as O, reach
reach.TAUS = [15, 30]

def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default="results/arm_long"); a = ap.parse_args()
    R = {}
    for du, df in ((125, 125), (137.5, 137.5), (150, 150), (175, 150), (150, 175), (200, 200)):
        cfg = chain.Cfg(f"bl_{du}_{df}", du=du / 1000, df=df / 1000)
        ok_b = None; ok_win = {}
        for b in np.arange(0, 91, 2.0):
            reach.SIDE_OFFSET = b + 35.0
            ok, win = O.best_at(cfg, 57.0, 0.0, b + 50.0, "W", 15)
            if ok:
                ok_b = float(b); ok_win[float(b)] = win
        R[f"{du:g}/{df:g}"] = dict(max_border_mm=ok_b, windows={str(k): v for k, v in ok_win.items() if k in (10.0, 24.0, 26.0, 40.0, 50.0, 60.0)})
        print(du, df, "max border", ok_b, R[f"{du:g}/{df:g}"]["windows"], flush=True)
    Path(a.out).mkdir(parents=True, exist_ok=True); (Path(a.out) / "border_limit.json").write_text(json.dumps(R, indent=1))

if __name__ == "__main__":
    main()
