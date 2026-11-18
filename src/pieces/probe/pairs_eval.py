"""Probe policy + fusion on REAL square-level pairs (issue #21). CPU. python src/pieces/probe/pairs_eval.py [--min_gap 8 --max_diff 8]
Pair = two photos A, B of the same game / board sequence whose labels differ on <= max_diff squares; A is the first look ('overhead': elev >= 45 deg), B the probe (elev(B) <= elev(A) - min_gap).
Each A is used once, with its partner B of fewest differing squares (ties: larger elevation gap). Evaluation squares = the SHARED squares (same label in A and B). The planner sees only A's
posterior (restricted to the shared squares) and the wrist confusion matrix C estimated on OTHER games / folds from 30-60 deg photos; a probe at square s returns B's calibrated posterior at s,
fused into A's. Metrics per budget N: wrong squares per board, boards with all shared squares right, residual share of the N=0 errors; bootstrap over groups (games / sequences)."""
import argparse
import json
import os
import pickle
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from core import expected_gain, fenit_groups, fit_full, fuse, posteriors, uncertainty, wrist_confusion  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--min_gap", type=float, default=8.0)
ap.add_argument("--max_diff", type=int, default=8)
ap.add_argument("--elev_first", type=float, default=45.0)
ap.add_argument("--reader", default="same", help="same = the overhead model also reads the probe photo; t2 = the ChessReD-only plain-crop ViT-S (decorrelated reader)")
ap.add_argument("--tag", default="same")
a = ap.parse_args()
OUT = "results/pieces/probe"
R = pickle.load(open(f"{OUT}/raw.pkl", "rb"))
PA = pickle.load(open(f"{OUT}/post_all.pkl", "rb"))
BUDGETS = [0, 1, 2, 4, 8, 64]
S = {}
for r in R:
    S.setdefault(r["set"], []).append(r)


def posts(name, cn):
    P, y, e = PA[name]
    P = P[cn]
    return [P[i * 64:(i + 1) * 64] for i in range(len(y) // 64)]


# prior = class frequency of the validation sets
yv = np.concatenate([r["y"] for r in S["vid_val"] + S["reds_val"]]).astype(int)
PRIOR = (np.bincount(yv, minlength=13) + 1.0) / (len(yv) + 13)

def t2_posts():
    """calibrated posteriors of the second reader (raw_t2.pkl): Fenit by game-grouped CV (per-elevation T), ChessReD by the val fit"""
    R2 = pickle.load(open(f"{OUT}/raw_t2.pkl", "rb"))
    S2 = {}
    for r in R2:
        S2.setdefault(r["set"], []).append(r)
    fe = S2["fenit"]
    gg = fenit_groups(fe)
    rng_ = np.random.default_rng(0)
    fold = rng_.permutation(gg.max() + 1)[gg] % 5
    pf = [None] * len(fe)
    for k in range(5):
        cal = fit_full([r for r, f in zip(fe, fold) if f != k], bins=True)
        for i, (r, f) in enumerate(zip(fe, fold)):
            if f == k:
                pf[i] = posteriors(r, cal)
    cal_r = fit_full(S2["reds_val"])
    return pf, [posteriors(r, cal_r) for r in S2["reds_val"] + S2["reds_test"]]


sets = {}
fen = S["fenit"]
g = fenit_groups(fen)
sets["fenit"] = dict(rs=fen, P=posts("fenit", "regime_Tbin(cv)"), grp=list(g))
rr = S["reds_val"] + S["reds_test"]
games = {r["video"]: i for i, r in enumerate(sorted(rr, key=lambda r: r["video"]))}
sets["chessred"] = dict(rs=rr, P=posts("reds_val", "val_T") + posts("reds_test", "val_T"), grp=[r["video"] for r in rr])
for nm in ("fenit", "chessred"):
    sets[nm]["grp"] = [str(x) for x in sets[nm]["grp"]]
    sets[nm]["PB"] = sets[nm]["P"]
if a.reader == "t2":
    sets["fenit"]["PB"], sets["chessred"]["PB"] = t2_posts()


def make_pairs(d):
    rs = d["rs"]
    Y = np.array([r["y"] for r in rs])
    el = np.array([r["elev"] for r in rs])
    pairs = []
    for i in range(len(rs)):
        if el[i] < a.elev_first:
            continue
        cand = [j for j in range(len(rs)) if j != i and d["grp"][j] == d["grp"][i] and el[j] <= el[i] - a.min_gap and (Y[i] != Y[j]).sum() <= a.max_diff]
        if not cand:
            continue
        j = min(cand, key=lambda j: ((Y[i] != Y[j]).sum(), -(el[i] - el[j])))
        pairs.append((i, j))
    return pairs


_CM = {}


def conf_matrix(d, exclude_groups):
    key = (id(d), tuple(sorted(exclude_groups)))
    if key in _CM:
        return _CM[key]
    pr, tr = [], []
    for r, P, gp in zip(d["rs"], d["PB"], d["grp"]):
        if gp in exclude_groups or not (30 <= r["elev"] < 60):
            continue
        pr.append(P.argmax(1))
        tr.append(r["y"])
    _CM[key] = wrist_confusion(np.concatenate(pr), np.concatenate(tr).astype(int))
    return _CM[key]


def run_pair(PA_, PB_, y, shared, C, policy, N, rng, alpha, beta):
    """returns number of wrong shared squares after N probes"""
    Pm = PA_.copy()
    idx = np.where(shared)[0]
    sub = PA_[idx]
    # restrict the planner to the shared squares by planning on the sub-board (indices mapped back)
    if N >= len(idx):
        chosen = list(range(len(idx)))
    else:
        s = {"eer": lambda: expected_gain(sub, C), "entropy": lambda: uncertainty(sub)["entropy"], "pmax": lambda: uncertainty(sub)["score"]}.get(policy)
        if policy == "random":
            occ = np.where(sub.argmax(1) > 0)[0]
            pool = occ if len(occ) >= N else np.arange(len(idx))
            chosen = list(rng.choice(pool, N, replace=False))
        elif policy == "oracle":
            wrong = np.where(sub.argmax(1) != y[idx])[0]
            chosen = list(wrong[:N]) + list(np.argsort(sub.max(1))[: max(0, N - len(wrong))])
        else:
            chosen = list(np.argsort(-s())[:N])
    for c in chosen:
        sq = idx[c]
        Pm[sq] = fuse(PA_[sq], PB_[sq], alpha, beta, PRIOR)
    return int((Pm[idx].argmax(1) != y[idx]).sum())


def nll_fused(prs, alpha, beta, cm):
    t = 0.0
    n = 0
    for (PA_, PB_, y, shared) in prs:
        idx = np.where(shared)[0]
        f = fuse(PA_[idx], PB_[idx], alpha, beta, PRIOR)
        t += -np.log(f[np.arange(len(idx)), y[idx]]).sum()
        n += len(idx)
    return t / n


res = {}
for nm, d in sets.items():
    pairs = make_pairs(d)
    print(nm, "pairs", len(pairs), "A elev median", np.median([d["rs"][i]["elev"] for i, _ in pairs]), "gap median", np.median([d["rs"][i]["elev"] - d["rs"][j]["elev"] for i, j in pairs]),
          "shared squares median", np.median([(d["rs"][i]["y"] == d["rs"][j]["y"]).sum() for i, j in pairs]))
    gl = sorted({d["grp"][i] for i, _ in pairs})
    rng_f = np.random.default_rng(1)
    fold_of = {x: k % 4 for k, x in enumerate(rng_f.permutation(gl))}
    items = []
    for i, j in pairs:
        y = d["rs"][i]["y"].astype(int)
        sh = d["rs"][i]["y"] == d["rs"][j]["y"]
        items.append(dict(A=d["P"][i], B=d["PB"][j], y=y, shared=sh, grp=d["grp"][i], fold=fold_of[d["grp"][i]], eA=d["rs"][i]["elev"]))
    # fit alpha, beta per fold (train on the other folds), evaluate on the held-out fold
    grid = [(al, be) for al in (0.4, 0.6, 0.8, 1.0) for be in (0.4, 0.6, 0.8, 1.0)]
    ab = {}
    for k in range(4):
        tr = [(it["A"], it["B"], it["y"], it["shared"]) for it in items if it["fold"] != k]
        ab[k] = min(grid, key=lambda g_: nll_fused(tr, *g_, None)) if tr else (1.0, 1.0)
    print(nm, "fitted (alpha,beta) per fold", ab)
    rows = {}
    for pol in ("random", "entropy", "pmax", "eer", "oracle"):
        for N in BUDGETS:
            if pol != "random" and N == 0 and pol != "eer":
                continue
            per = []
            for it in items:
                C = conf_matrix(d, {it["grp"]}) if True else None
                al, be = ab[it["fold"]]
                reps = 20 if pol == "random" else 1
                w = np.mean([run_pair(it["A"], it["B"], it["y"], it["shared"], C, pol, N, np.random.default_rng(s), al, be) for s in range(reps)])
                per.append(w)
            rows[f"{pol}|{N}"] = per
    # naive alpha=beta=1 for eer
    for N in BUDGETS:
        rows[f"eer_naive|{N}"] = [run_pair(it["A"], it["B"], it["y"], it["shared"], conf_matrix(d, {it["grp"]}), "eer", N, np.random.default_rng(0), 1.0, 1.0) for it in items]
    # wrist-only: replace A by B on all shared squares
    wo = [int((it["B"][it["shared"]].argmax(1) != it["y"][it["shared"]]).sum()) for it in items]
    base = np.array(rows["eer|0"])
    grp = np.array([it["grp"] for it in items])
    ug = sorted(set(grp))
    rb = np.random.default_rng(0)

    def ci(v):
        bs = []
        for _ in range(500):
            pick = rb.choice(ug, len(ug))
            m = np.concatenate([np.where(grp == x)[0] for x in pick])
            bs.append(v[m].mean())
        return [float(np.percentile(bs, 2.5)), float(np.percentile(bs, 97.5))]

    out = {"n_pairs": len(items), "n_groups": len(ug), "wrong_per_board_no_probe": float(base.mean()), "wrist_only_wrong_per_board": float(np.mean(wo)), "rows": {}}
    n_wrong_total = float(base.sum())
    for k, v in rows.items():
        v = np.array(v, float)
        out["rows"][k] = dict(wrong_per_board=float(v.mean()), ci=ci(v), residual_share=float(v.sum() / max(n_wrong_total, 1e-9)), boards_right=float((v == 0).mean()))
    # steep subset
    st = np.array([it["eA"] >= 55 for it in items])
    out["steep55"] = {"n": int(st.sum()), **{k: float(np.array(rows[k], float)[st].mean()) for k in ("eer|0", "eer|2", "eer|4", "eer|8", "random|4", "oracle|4")}} if st.sum() else {}
    res[nm] = out
    print(f"--- {nm}: wrong squares per board (shared squares), residual share, boards fully right")
    for pol in ("random", "entropy", "pmax", "eer", "eer_naive", "oracle"):
        print(f"{pol:10s}", " ".join(f"N={N}:{out['rows'][f'{pol}|{N}']['wrong_per_board']:.2f}({100 * out['rows'][f'{pol}|{N}']['boards_right']:.0f}%)" for N in BUDGETS if f"{pol}|{N}" in out["rows"]))
    print("wrist-only", out["wrist_only_wrong_per_board"], "steep>=55", out["steep55"])
json.dump(res, open(f"{OUT}/pairs_eval_{a.tag}.json", "w"), indent=1)
