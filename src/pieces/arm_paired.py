# ruff: noqa: SIM115
"""Paired bootstrap over test boards for differences between arms (same boards, 2,000 resamples).
  python src/pieces/arm_paired.py data/chessred A1=results/pieces/eval_A1 A0=results/pieces/eval_A0 ...  (first = reference)"""

import os
import pickle
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "data"))
from chessred import ChessReD

ds = ChessReD(sys.argv[1])
test = sorted(set(ds.split_ids("chessred2k/test")) & set(ds.corners))
y = np.stack([ds.labels(i) for i in test])
accs = {}
for spec in sys.argv[2:]:
    arm, d = spec.split("=")
    for tag in ("gt", "det"):
        D = pickle.load(open(os.path.join(d, "preds.pkl"), "rb"))[(tag, "lum")]
        p = np.stack([np.where(D[i][0] == 0, 0, D[i][0] + 6 * (D[i][1] == 1)) for i in test])
        accs[(arm, tag)] = (p == y).mean(1)
rng = np.random.default_rng(1)
idx = [rng.integers(0, len(test), len(test)) for _ in range(2000)]
ref = sys.argv[2].split("=")[0]
for tag in ("gt", "det"):
    for spec in sys.argv[3:]:
        arm = spec.split("=")[0]
        d = [100 * (accs[(arm, tag)][i] - accs[(ref, tag)][i]).mean() for i in idx]
        print(f"{arm} - {ref} ({tag} corners): per-square accuracy {100 * (accs[(arm, tag)] - accs[(ref, tag)]).mean():+.2f} points, 95% CI [{np.percentile(d, 2.5):+.2f}, {np.percentile(d, 97.5):+.2f}]")
