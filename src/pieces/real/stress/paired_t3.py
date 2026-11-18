"""Paired bootstrap over photos for the crop-shape / backbone arms: ChessReD2K test (GT corners; squares % and exact boards %) and Fenit (squares %). A - B."""
import json
import pickle
import sys

import numpy as np

sys.path[:0] = ["src/data", "src/board"]
from chessred import ChessReD

ds = ChessReD("data/chessred")
T = "results/pieces/real/stress/t2"
rng = np.random.default_rng(0)


def cr(name):
    P = pickle.load(open(f"{T}/{name}/eval/preds.pkl", "rb"))[("gt", "lum")]
    out = {}
    for i, (typ, side) in P.items():
        pred = np.where(typ == 0, 0, typ + 6 * (side == 1))
        out[i] = pred == ds.labels(i)
    return out


def fe(tag):
    return {r["id"]: np.array(r["pred"]) == np.array(r["y"]) for r in json.load(open(f"results/pieces/real/stress/fenit/fenit_{tag}.json"))}


def paired(a, b, f):
    ids = sorted(set(a) & set(b))
    d = np.array([f(a[i]) - f(b[i]) for i in ids]) * 100
    bs = [d[rng.integers(0, len(d), len(d))].mean() for _ in range(2000)]
    return f"{d.mean():+.2f} (95% CI {np.percentile(bs, 2.5):+.2f} to {np.percentile(bs, 97.5):+.2f}), n={len(d)}"


pairs = [("r18upright", "r18"), ("r18tight", "r18"), ("vitft", "r18")]
out = {}
for A, B in pairs:
    ca, cb = cr(f"{A}_full"), cr(f"{B}_full")
    fa, fb = fe(A), fe(B)
    out[f"{A}-{B}"] = {"chessred_squares": paired(ca, cb, lambda x: x.mean()), "chessred_exact": paired(ca, cb, lambda x: float(x.all())), "fenit_squares": paired(fa, fb, lambda x: x.mean()), "fenit_exact": paired(fa, fb, lambda x: float(x.all()))}
    print(A, "-", B, json.dumps(out[f"{A}-{B}"], indent=1))
json.dump(out, open("results/pieces/real/stress/paired_t3.json", "w"), indent=1)
