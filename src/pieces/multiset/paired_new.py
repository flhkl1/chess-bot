"""Paired bootstrap over photos/frames, NEW multiset ViT-S upright minus a baseline, on every test set (squares % and exact boards %).  python paired_new.py baseline_name"""
import json
import pickle
import sys

import numpy as np

sys.path[:0] = ["src/data", "src/board"]
from chessred import ChessReD

B = sys.argv[1]
NEW = sys.argv[2] if len(sys.argv) > 2 else "multiset_vits_upright"
RM, RS = "results/pieces/multiset", "results/pieces/real/stress"
rng = np.random.default_rng(0)
ds = ChessReD("data/chessred")


def paired(a, b):
    ids = sorted(set(a) & set(b))
    out = {}
    for nm, f in (("squares", lambda x: x.mean() * 100), ("exact", lambda x: float(x.all()) * 100)):
        d = np.array([f(a[i]) - f(b[i]) for i in ids])
        bs = [d[rng.integers(0, len(d), len(d))].mean() for _ in range(2000)]
        out[nm] = f"{d.mean():+.2f} ({np.percentile(bs, 2.5):+.2f},{np.percentile(bs, 97.5):+.2f})"
    return out, len(ids)


def video(m):
    return {r["id"]: np.array(r["pred"]) == np.array(r["y"]) for r in json.load(open(f"{RM}/eval/{m}/video_test.rows.json"))}


def fenit(m):
    return {r["id"]: np.array(r["pred"]) == np.array(r["y"]) for r in json.load(open(f"{RS}/fenit/fenit_all_{m}.json"))}


def chessred(m):
    p = {"base": "results/pieces/real/base/eval", "vitft_headroom": f"{RS}/t2/vitft_full/eval", "r18_upright": f"{RS}/t2/r18upright_full/eval"}.get(m, f"{RM}/eval/{m}/chessred_eval")
    P = pickle.load(open(f"{p}/preds.pkl", "rb"))[("gt", "lum")]
    return {i: np.where(t == 0, 0, t + 6 * (s == 1)) == ds.labels(i) for i, (t, s) in P.items()}


def chessq(m, which):
    tag = f"{m}_v2r2"
    rows = [r for r in json.load(open(f"{RS}/chessq_{tag}.json")) if r["scenario"] == which and (which == "auto" or r["detected"])]
    return {r["id"]: (np.array(r["pred_auto"]) == np.array(r["y"])) if r["detected"] else np.zeros(64, bool) for r in rows}


res = {}
for nm, fa, fb in (("video test (accepted frames)", video, video), ("ChessReD test", chessred, chessred), ("Fenit (299)", fenit, fenit)):
    res[nm] = paired(fa(NEW), fb(B))
for nm, which in (("ChessQ automatic (50)", "auto"), ("ChessQ verified (30)", "verified")):
    res[nm] = paired(chessq(NEW, which), chessq(B, which))
for k, (v, n) in res.items():
    print(f"{NEW} - {B} | {k:30s} n={n:5d} squares {v['squares']}  exact {v['exact']}")
json.dump({k: v[0] for k, v in res.items()}, open(f"{RM}/eval/paired_{NEW}_vs_{B}.json", "w"), indent=1)
