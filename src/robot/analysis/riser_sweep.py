#!/usr/bin/env python3
"""Option (d2) in detail: the extended arm on a riser of height H (base plane H mm above the table) with the pan axis `dm` mm from the board edge
(negative = the arm base overhangs the board). Writes riser.json: for every (H, dm) the smallest tilt at which 57 mm squares are fully workable
and the largest workable square size at 15/30/45 deg."""
import argparse
import json
from pathlib import Path

import chain
import options57 as O
import reach
reach.R_MIN = 80.0

ap = argparse.ArgumentParser(); ap.add_argument("--out", default="results/arm_57mm"); a = ap.parse_args()
ext = chain.Cfg("extended", du=0.05, df=0.05)
R = []
for H in (23.5 + 0, 90, 110, 135, 160, 190):
    for dm in (60, 40, 20, 0, -20, -40, -60, -80):
        delta = -(H - 0.0)
        mt = O.min_tilt(ext, 57.0, "W", delta, float(dm))
        row = dict(H=H, dm=dm, min_tilt_57=mt, **{f"smax_W{t}": O.smax(ext, t, "W", delta, float(dm)) for t in (15, 30, 45)})
        R.append(row); print(row, flush=True)
Path(a.out).mkdir(parents=True, exist_ok=True)
(Path(a.out) / "riser.json").write_text(json.dumps(R, indent=1))
