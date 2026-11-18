"""Class-pool simulation of many probes (issue #21, evaluation (b)). CPU. python src/pieces/probe/sim_pool.py
First look = a Fenit photo (steep: elev >= 50 deg; its calibrated posterior from the grouped CV). Wrist look at square s with true class c = the stored calibrated posterior of a RANDOM square of the
same true class c from a pool of 30-60 deg photos (the photo itself and its whole game sequence excluded): errors of the two looks are then independent (optimistic about correlation) but the
wrist accuracy is real. Pools: 'fenit' (same board and set, other sequences: pessimistic accuracy) and 'indist' (ChessReD test+val and held-out video frames, 30-60 deg: optimistic accuracy).
Policies: random / entropy / EER (confusion C from the pool) / oracle. Fusion tempered product (0.6, 0.6) and naive (1, 1). Metric per N: wrong squares per board, boards fully right."""
import json
import os
import pickle
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from core import expected_gain, fenit_groups, fuse, uncertainty, wrist_confusion

OUT = "results/pieces/probe"
R = pickle.load(open(f"{OUT}/raw.pkl", "rb"))
PA = pickle.load(open(f"{OUT}/post_all.pkl", "rb"))
S = {}
for r in R:
    S.setdefault(r["set"], []).append(r)


def posts(name, cn):
    P, y, e = PA[name]
    return [P[cn][i * 64:(i + 1) * 64] for i in range(len(y) // 64)]


fen, Pf = S["fenit"], posts("fenit", "regime_Tbin(cv)")
grp = fenit_groups(fen)
yv = np.concatenate([r["y"] for r in S["vid_val"] + S["reds_val"]]).astype(int)
PRIOR = (np.bincount(yv, minlength=13) + 1.0) / (len(yv) + 13)


def pool(rs, Ps, excl=None, groups=None):
    """per true class: array of posteriors (n,13) from 30-60 deg photos"""
    d = {c: [] for c in range(13)}
    for k, (r, P) in enumerate(zip(rs, Ps)):
        if not (30 <= r["elev"] < 60) or (excl is not None and groups[k] == excl):
            continue
        for c in range(13):
            m = r["y"] == c
            if m.any():
                d[c].append(P[m])
    return {c: np.concatenate(v) for c, v in d.items() if v}


ind_rs = S["reds_val"] + S["reds_test"] + S["vid_test"]
ind_P = posts("reds_val", "val_T") + posts("reds_test", "val_T") + posts("vid_test", "val_T")
POOLS = {"indist": pool(ind_rs, ind_P)}
# confusion from the pools
def C_of(pl):
    pr, tr = [], []
    for c, P in pl.items():
        pr.append(P.argmax(1))
        tr.append(np.full(len(P), c))
    return wrist_confusion(np.concatenate(pr), np.concatenate(tr))


BUD = [0, 1, 2, 4, 8, 16]
res = {}
first = [i for i, r in enumerate(fen) if r["elev"] >= 50]
print("first looks:", len(first), "photos with elev >= 50")
for pname in ("fenit", "indist"):
    rng = np.random.default_rng(0)
    acc = {}
    for al, be, fname in ((0.6, 0.6, "tempered"), (1.0, 1.0, "naive")):
        for pol in ("random", "entropy", "eer", "oracle"):
            for N in BUD:
                w, ok = [], []
                for i in first:
                    pl = POOLS["indist"] if pname == "indist" else pool(fen, Pf, grp[i], grp)
                    C = C_of(pl)
                    P0 = Pf[i].copy()
                    y = fen[i]["y"].astype(int)
                    wrong = np.where(P0.argmax(1) != y)[0]
                    if pol == "random":
                        occ = np.where(P0.argmax(1) > 0)[0]
                        ch = list(rng.choice(occ, min(N, len(occ)), replace=False))
                    elif pol == "entropy":
                        ch = list(np.argsort(-uncertainty(P0)["entropy"])[:N])
                    elif pol == "eer":
                        ch = list(np.argsort(-expected_gain(P0, C))[:N])
                    else:
                        ch = list(wrong[:N]) + list(np.argsort(P0.max(1))[: max(0, N - len(wrong))])
                    P1 = P0.copy()
                    for s in ch:
                        c = y[s]
                        if c in pl:
                            Pw = pl[c][rng.integers(len(pl[c]))]
                            P1[s] = fuse(P0[s], Pw, al, be, PRIOR)
                    nw = int((P1.argmax(1) != y).sum())
                    w.append(nw)
                    ok.append(nw == 0)
                acc[f"{fname}|{pol}|{N}"] = dict(wrong_per_board=float(np.mean(w)), boards_right=float(np.mean(ok)))
    res[pname] = acc
    print(f"--- pool={pname}: wrong squares per board (boards fully right %) for N = {BUD}")
    for fname in ("tempered", "naive"):
        for pol in ("random", "entropy", "eer", "oracle"):
            print(f"{fname:9s}{pol:8s}", " ".join(f"{acc[f'{fname}|{pol}|{N}']['wrong_per_board']:.2f}({100 * acc[f'{fname}|{pol}|{N}']['boards_right']:.0f})" for N in BUD))
res["n_first"] = len(first)
json.dump(res, open(f"{OUT}/sim_pool.json", "w"), indent=1)
