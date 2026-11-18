"""Paired bootstrap (over the verified ChessQ photos) of the squares-% difference between two scored models: chessq_paired.py tagA tagB (A - B), orientation rule (i)."""
import json
import sys

import numpy as np

R = "results/pieces/real/stress"
acc = {}
for t in sys.argv[1:3]:
    rows = [r for r in json.load(open(f"{R}/chessq_{t}.json")) if r["scenario"] == "verified" and r["detected"]]
    acc[t] = {r["id"]: (np.array(r["pred_auto"]) == np.array(r["y"])).mean() for r in rows}
ids = sorted(acc[sys.argv[1]])
d = np.array([acc[sys.argv[1]][i] - acc[sys.argv[2]][i] for i in ids]) * 100
rng = np.random.default_rng(0)
b = [d[rng.integers(0, len(d), len(d))].mean() for _ in range(2000)]
print(f"{sys.argv[1]} - {sys.argv[2]}: {d.mean():+.1f} points (95% CI {np.percentile(b, 2.5):+.1f} to {np.percentile(b, 97.5):+.1f}), photos better {int((d > 0).sum())} / worse {int((d < 0).sum())} of {len(d)}")
