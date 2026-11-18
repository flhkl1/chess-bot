#!/usr/bin/env python3
"""Option (a) refined: minimum extra length for 57 mm, by how the extension is split between upper arm and forearm.
Extra length E is measured beyond the extended arm (+50/+50), i.e. link length = stock + 50 + share."""
import argparse
import json
from pathlib import Path

import chain
import options57 as O

ap = argparse.ArgumentParser(); ap.add_argument("--out", default="results/arm_57mm"); a = ap.parse_args()
R = []
for E in (90, 110, 130, 150):
    for share_u in (0.5, 0.75, 1.0):
        du = 0.05 + E * share_u / 1000; df = 0.05 + E * (1 - share_u) / 1000
        cfg = chain.Cfg(f"r_{E}_{int(share_u*100)}", du=du, df=df)
        row = dict(E=E, share_u=share_u, upper_total_mm=round(du * 1000), fore_total_mm=round(df * 1000),
                   min_tilt_57=O.min_tilt(cfg, 57.0), **{f"smax_W{t}": O.smax(cfg, t) for t in (15, 30, 45)})
        R.append(row); print(row, flush=True)
Path(a.out).mkdir(parents=True, exist_ok=True)
(Path(a.out) / "refine.json").write_text(json.dumps(R, indent=1))
