"""Calibration + uncertainty evaluation (issue #21). CPU. python src/pieces/probe/calib_eval.py  -> results/pieces/probe/calib.json (+ calib_models.json)
Calibrators: raw (T=1,a=4,b=.475) | val-only (T,a,b by 13-class NLL on vid_val + reds_val) | regime-aware: per-elevation-bin T, and confusion recalibration, both fitted on
Fenit with game-grouped 5-fold CV (scored on the held-out folds; for the other sets, fitted on all Fenit)."""
import json
import os
import pickle
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from core import ebin, ece, fit_calibration, fit_recal, posteriors, uncertainty

OUT = "results/pieces/probe"
R = pickle.load(open(f"{OUT}/raw.pkl", "rb"))
S = {}
for r in R:
    S.setdefault(r["set"], []).append(r)


def stack(rs):
    return np.concatenate([r["type"] for r in rs]), np.concatenate([r["lum"] for r in rs]), np.concatenate([r["y"] for r in rs]).astype(int), np.concatenate([[ebin(r["elev"])] * 64 for r in rs])


def fenit_groups(rs, thr=12):
    Y = np.array([r["y"] for r in rs])
    d = (Y[:, None] != Y[None]).sum(-1)
    lab = -np.ones(len(rs), int)
    c = 0
    for i in range(len(rs)):
        if lab[i] < 0:
            st = [i]
            lab[i] = c
            while st:
                j = st.pop()
                for k in np.where((d[j] <= thr) & (lab < 0))[0]:
                    lab[k] = c
                    st.append(k)
            c += 1
    return lab


def metrics(P, Y, E):
    """P (n,13), Y (n,), E (n,) elevation bin -> dict of calibration numbers"""
    pm, top = P.max(1), P.argmax(1)
    ok = (top == Y).astype(float)
    occ = Y > 0
    d = dict(n=int(len(Y)), n_occ=int(occ.sum()), acc_all=float(ok.mean()), acc_occ=float(ok[occ].mean()), ece_all=ece(pm, ok), ece_occ=ece(pm[occ], ok[occ]), nll=float(-np.log(P[np.arange(len(Y)), Y]).mean()),
             brier=float(((P - np.eye(13)[Y]) ** 2).sum(1).mean()), mean_conf_occ=float(pm[occ].mean()), auroc_err_occ=auroc(1 - pm[occ], 1 - ok[occ]))
    return d


def auroc(score, pos):
    pos = pos.astype(bool)
    if pos.all() or (~pos).all():
        return float("nan")
    from scipy.stats import rankdata

    r = rankdata(score)
    return float((r[pos].sum() - pos.sum() * (pos.sum() + 1) / 2) / (pos.sum() * (~pos).sum()))


def probs(rs, cal):
    return np.concatenate([posteriors(r, cal) for r in rs])


# ---- calibrators
Lv, lv, yv, ev = stack(S["vid_val"] + S["reds_val"])
cal_val = fit_calibration(Lv, lv, yv)
fen = S["fenit"]
grp = fenit_groups(fen)
folds = np.array([hash(int(g)) % 5 for g in grp])
rng = np.random.default_rng(0)
perm = rng.permutation(grp.max() + 1)
folds = perm[grp] % 5
print("val calibrator", cal_val, "| fenit groups", grp.max() + 1)
models = {"raw": None, "val_T": cal_val}


def fit_regime(rs, base):
    L, l, y, e = stack(rs)
    cb = fit_calibration(L, l, y, bins=e, init=(base["T"], base["a"], base["b"]))
    cT = dict(cb)
    cR = fit_calibration(L, l, y, init=(base["T"], base["a"], base["b"]))
    cR["recal"] = fit_recal(L, y, e, cR["T"])
    return cb, cR


cal_bin_all, cal_rec_all = fit_regime(fen, cal_val)
print("fenit-fit Tbin", cal_bin_all["Tbin"], "a,b", cal_bin_all["a"], cal_bin_all["b"])
json.dump({"val_T": cal_val, "fenit_Tbin": cal_bin_all, "fenit_recal_T": cal_rec_all["T"], "fenit_recal": cal_rec_all["recal"].tolist()}, open(f"{OUT}/calib_models.json", "w"), indent=1)

res = {}
P_by = {}  # per set, per calibrator: (n,13) in the order of stack()
for name in ("vid_val", "vid_test", "reds_val", "reds_test", "fenit"):
    rs = S[name]
    L, l, y, e = stack(rs)
    P = {"raw": probs(rs, {"T": 1.0, "a": 4.0, "b": 0.475}), "val_T": probs(rs, cal_val)}
    if name == "fenit":  # grouped CV
        pb, pr = np.zeros((len(y), 13)), np.zeros((len(y), 13))
        for k in range(5):
            tr = [r for r, f in zip(rs, folds) if f != k]
            cb, cR = fit_regime(tr, cal_val)
            for i, (r, f) in enumerate(zip(rs, folds)):
                if f == k:
                    pb[i * 64:(i + 1) * 64] = posteriors(r, cb)
                    pr[i * 64:(i + 1) * 64] = posteriors(r, cR)
        P["regime_Tbin(cv)"], P["regime_recal(cv)"] = pb, pr
    else:
        P["regime_Tbin(fenit)"] = probs(rs, cal_bin_all)
        P["regime_recal(fenit)"] = probs(rs, cal_rec_all)
    P_by[name] = (P, y, e)
    res[name] = {}
    for cn, p in P.items():
        res[name][cn] = {"all": metrics(p, y, e), **{f"elev_bin{b}": metrics(p[e == b], y[e == b], e[e == b]) for b in range(3) if (e == b).sum() > 200 and ((y[e == b]) > 0).sum() > 50}}
        m = res[name][cn]["all"]
        print(f"{name:9s} {cn:20s} acc_occ {m['acc_occ']:.3f} ECE_occ {m['ece_occ']:.3f} ECE_all {m['ece_all']:.4f} NLL {m['nll']:.3f} conf_occ {m['mean_conf_occ']:.3f} AUROC {m['auroc_err_occ']:.3f}")

# ---- uncertainty predicts errors: share of piece-TYPE... (13-class) errors of a board that fall in its k most uncertain squares, by score
def topk_share(name, cn, score_key, ks=(1, 2, 4, 8), rng=np.random.default_rng(0)):
    P, y, e = P_by[name]
    P = P[cn]
    nb = len(y) // 64
    got = {k: 0 for k in ks}
    rnd = {k: 0 for k in ks}
    tot = 0
    for i in range(nb):
        p, t = P[i * 64:(i + 1) * 64], y[i * 64:(i + 1) * 64]
        wrong = p.argmax(1) != t
        tot += wrong.sum()
        sc = uncertainty(p)[score_key] if score_key != "random" else rng.random(64)
        sc = -sc if score_key == "margin" else sc
        o = np.argsort(-sc)
        for k in ks:
            got[k] += wrong[o[:k]].sum()
    return {k: float(got[k] / max(tot, 1)) for k in ks}, int(tot)


unc = {}
for name, cn in (("fenit", "regime_Tbin(cv)"), ("fenit", "val_T"), ("vid_test", "val_T"), ("reds_test", "val_T")):
    for sk in ("score", "entropy", "margin", "type_entropy", "random"):
        sh, tot = topk_share(name, cn, sk)
        unc[f"{name}|{cn}|{sk}"] = {"share_of_errors_in_top_k": sh, "n_errors": tot}
    print(name, cn, "errors", tot, "share in top-k by 1-pmax", unc[f"{name}|{cn}|score"]["share_of_errors_in_top_k"], "random", unc[f"{name}|{cn}|random"]["share_of_errors_in_top_k"])

# risk-coverage on occupied squares
rc = {}
for name, cn in (("fenit", "regime_Tbin(cv)"), ("fenit", "val_T"), ("vid_test", "val_T"), ("reds_test", "val_T")):
    P, y, e = P_by[name]
    p = P[cn]
    occ = y > 0
    pm, ok = p.max(1)[occ], (p.argmax(1) == y)[occ]
    o = np.argsort(-pm)
    cov = np.arange(1, len(o) + 1) / len(o)
    risk = np.cumsum(~ok[o]) / np.arange(1, len(o) + 1)
    sel = [int(np.searchsorted(cov, c)) for c in (0.5, 0.7, 0.9, 1.0)]
    rc[f"{name}|{cn}"] = {"coverage": [0.5, 0.7, 0.9, 1.0], "error_rate": [float(risk[min(i, len(risk) - 1)]) for i in sel]}
    print(name, cn, "risk@cov .5/.7/.9/1:", np.round(rc[f"{name}|{cn}"]["error_rate"], 3))
json.dump({"calib": res, "uncertainty": unc, "risk_coverage": rc, "val_calibrator": cal_val}, open(f"{OUT}/calib.json", "w"), indent=1)
pickle.dump({k: (v[0], v[1], v[2]) for k, v in P_by.items()}, open(f"{OUT}/post_all.pkl", "wb"))
