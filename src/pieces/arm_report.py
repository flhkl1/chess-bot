# ruff: noqa: SIM115, B023
"""Compare experiment arms on the ChessReD2K test split from each arm's preds.pkl (written by eval_chessred.py).

  python src/pieces/arm_report.py data/chessred results/pieces/arms.json A0=results/pieces/eval_A0 A1=... [--rule lum]
Per arm and corner mode (gt / det): 13-class per-square accuracy, boards all-64 right, mean wrong squares per board,
recall of K/Q/B/N, counts K->Q, K->B, P->B; 95% bootstrap CIs over boards (2,000 resamples, fixed seed).
"""

import json
import os
import pickle
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "data"))
from chessred import ChessReD

root, out = sys.argv[1], sys.argv[2]
rule = "lum"
args = [a for a in sys.argv[3:] if not a.startswith("--")]
if "--rule" in sys.argv:
    rule = sys.argv[sys.argv.index("--rule") + 1]
    args = [a for a in args if a != rule]
ds = ChessReD(root)
test = sorted(set(ds.split_ids("chessred2k/test")) & set(ds.corners))
Y = {i: ds.labels(i) for i in test}
rng = np.random.default_rng(0)
res = {}
for spec in args:
    arm, d = spec.split("=")
    P = pickle.load(open(os.path.join(d, "preds.pkl"), "rb"))
    for tag in ("gt", "det"):
        D = P[(tag, rule)]
        ids = [i for i in test if i in D]
        pred = np.stack([np.where(D[i][0] == 0, 0, D[i][0] + 6 * (D[i][1] == 1)) for i in ids])  # (n,64) 13-class
        y = np.stack([Y[i] for i in ids])
        ty = np.where(y == 0, 0, np.where(y <= 6, y, y - 6))
        tp = np.where(pred == 0, 0, np.where(pred <= 6, pred, pred - 6))
        ok = pred == y
        per_board = {
            "acc": ok.mean(1),
            "all64": ok.all(1).astype(float),
            "wrong": (~ok).sum(1).astype(float),
        }
        cls = {"K": 6, "Q": 5, "B": 3, "N": 2}
        cnt = {n: ((ty == c).sum(1).astype(float), ((ty == c) & (tp == c)).sum(1).astype(float)) for n, c in cls.items()}
        conf = {"K->Q": ((ty == 6) & (tp == 5)).sum(1), "K->B": ((ty == 6) & (tp == 3)).sum(1), "P->B": ((ty == 1) & (tp == 3)).sum(1)}

        def stat(idx):
            r = {k: float(v[idx].mean()) for k, v in per_board.items()}
            for n, (tot, hit) in cnt.items():
                r["recall_" + n] = float(hit[idx].sum() / max(tot[idx].sum(), 1))
            for k, v in conf.items():
                r[k] = float(v[idx].sum())
            return r

        full = stat(np.arange(len(ids)))
        boots = [stat(rng.integers(0, len(ids), len(ids))) for _ in range(2000)]
        ci = {k: [float(np.percentile([b[k] for b in boots], 2.5)), float(np.percentile([b[k] for b in boots], 97.5))] for k in full}
        res[f"{arm}|{tag}"] = {"n_boards": len(ids), "value": full, "ci95": ci}
json.dump(res, open(out, "w"), indent=1)
keys = ["acc", "all64", "wrong", "recall_K", "recall_Q", "recall_B", "recall_N", "K->Q", "K->B", "P->B"]
print("| arm | corners | " + " | ".join(keys) + " |")
print("|---|---|" + "---|" * len(keys))
for name, r in res.items():
    arm, tag = name.split("|")
    cells = []
    for k in keys:
        v, (lo, hi) = r["value"][k], r["ci95"][k]
        cells.append(f"{v:.1f} ({lo:.0f}-{hi:.0f})" if k in ("K->Q", "K->B", "P->B") else (f"{v:.2f} ({lo:.2f}-{hi:.2f})" if k == "wrong" else f"{100 * v:.1f}% ({100 * lo:.1f}-{100 * hi:.1f})"))
    print(f"| {arm} | {tag} | " + " | ".join(cells) + " |")
