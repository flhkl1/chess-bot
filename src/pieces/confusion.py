# ruff: noqa: SIM115
"""Per-class recall and confusion of the type prediction on ChessReD2K test (from eval_chessred.py's preds.pkl)."""

import os
import pickle
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "data"))
from chessred import ChessReD

root, pk = sys.argv[1], sys.argv[2]
tag = sys.argv[3] if len(sys.argv) > 3 else "gt"
ds = ChessReD(root)
test = set(ds.split_ids("chessred2k/test"))
P = pickle.load(open(pk, "rb"))[(tag, "oracle")]
names = ["empty", "P", "N", "B", "R", "Q", "K"]
C = np.zeros((7, 7), int)
side_err = 0
n_occ = 0
for iid, (typ, side) in P.items():
    if iid not in test:
        continue
    y = ds.labels(iid)
    yt = np.where(y == 0, 0, np.where(y <= 6, y, y - 6))
    ys = np.where(y == 0, -1, np.where(y <= 6, 0, 1))
    for a, b in zip(yt, typ, strict=True):
        C[a, b] += 1
    m = (typ > 0) & (yt > 0) & (typ == yt)
    side_err += int((side[m] != ys[m]).sum())
    n_occ += int(m.sum())
print("rows = true, cols = predicted:", names)
print(C)
print("recall:", {n: round(C[i, i] / C[i].sum(), 3) for i, n in enumerate(names)})
print("precision:", {n: round(C[i, i] / max(C[:, i].sum(), 1), 3) for i, n in enumerate(names)})
print(f"side wrong among squares with correct type: {side_err}/{n_occ}")
