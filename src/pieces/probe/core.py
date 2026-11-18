"""Wrist-probe core (issue #21): calibrated 13-class posteriors per square, uncertainty, probe planning, fusion. numpy only.
Classes: 0 = empty, 1-6 = PNBRQK (white), 7-12 = pnbrqk (black); squares in r*8+f order (a1 = 0).

  raw   = dict(type=(64,7) logits, lum=(64,), elev=float)   (from extract.py: the multiset ViT-S outputs)
  calib = dict(T=float, a=float, b=float, [Tbin={bin_edges, T list}], [recal=(7,7) matrix])  (fit_calibration)
  posteriors(raw, calib) -> (64,13);  uncertainty(post) -> dict;  plan_probes(post, budget, C) -> list of squares;  fuse(post_o, post_w, alpha, beta, prior) -> (64,13)"""
import os

import numpy as np
from scipy.optimize import minimize

EDGES = (45.0, 60.0)  # elevation bins: <45, 45-60, >=60


def softmax(z):
    z = z - z.max(-1, keepdims=True)
    e = np.exp(z)
    return e / e.sum(-1, keepdims=True)


def ebin(elev):
    return int(np.searchsorted(EDGES, elev, side="right"))


def p13_from(logits, lum, T, a, b, pw=None):
    """(n,7) type logits, (n,) lum -> (n,13) [P(empty), P(type) P(white), P(type) P(black)]; pw (n,) overrides the luminance-logistic colour model"""
    pt = softmax(logits.astype(np.float64) / T)
    if pw is None:
        pw = 1 / (1 + np.exp(-a * (lum.astype(np.float64) - b)))
    out = np.concatenate([pt[:, :1], pt[:, 1:] * pw[:, None], pt[:, 1:] * (1 - pw)[:, None]], 1)
    return np.clip(out, 1e-9, 1) / np.clip(out, 1e-9, 1).sum(1, keepdims=True)


RAW_CALIB = dict(T=1.0, a=4.0, b=0.475)


def colour_score(emb, logits, lum):
    """Board-level colour read (the deployed rule of src/pieces/sides.py): 2-means on the colour embeddings of the squares called occupied; the cluster with the higher mean
    luminance is White. Returns s (64,) = cos(e, centroid_white) - cos(e, centroid_black) for EVERY square (positive = white), and ok (False when the board has one side only,
    then the caller falls back to the luminance logistic)."""
    import sys

    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
    from sides import two_means

    e = emb.astype(np.float64)
    idx = np.where(logits.argmax(1) > 0)[0]
    if len(idx) < 2:
        return np.zeros(len(e)), False
    lab = two_means(e[idx])
    if lab.min() == lab.max():
        return np.zeros(len(e)), False
    c = [e[idx][lab == k].mean(0) for k in (0, 1)]
    c = [v / (np.linalg.norm(v) + 1e-9) for v in c]
    m = [lum[idx][lab == k].mean() for k in (0, 1)]
    w = int(np.argmax(m))
    return e @ c[w] - e @ c[1 - w], True


def pwhite(raw, calib):
    """P(white) per square: embedding-cluster colour with logistic slope calib['k'] when available, else the luminance logistic"""
    if "k" in calib and "emb" in raw:
        s, ok = colour_score(raw["emb"], raw["type"], raw["lum"])
        if ok:
            return 1 / (1 + np.exp(-calib["k"] * s))
    return 1 / (1 + np.exp(-calib["a"] * (raw["lum"].astype(np.float64) - calib["b"])))


def posteriors(raw, calib=RAW_CALIB):
    """(64,13) calibrated posterior. calib may carry per-elevation-bin temperatures `Tbin` (3 values, bins <45 / 45-60 / >=60 deg)
    and a type recalibration `recal` (3 bins x 7x7 row-stochastic: P(true type | predicted type)) applied to the type distribution."""
    T = calib["Tbin"][ebin(raw["elev"])] if "Tbin" in calib else calib["T"]
    if "recal" in calib:  # replace the type distribution with sum_pred p(pred) R[pred -> true] (confusion-style recalibration)
        pt = softmax(raw["type"].astype(np.float64) / T)
        pt = pt @ calib["recal"][ebin(raw["elev"])]
        lg = np.log(np.clip(pt, 1e-9, 1))
        return p13_from(lg, raw["lum"], 1.0, calib["a"], calib["b"], pwhite(raw, calib))
    return p13_from(raw["type"], raw["lum"], T, calib["a"], calib["b"], pwhite(raw, calib))


def fit_calibration(L, lum, y, bins=None, init=(1.0, 4.0, 0.475), pw=None):
    """Minimise the 13-class NLL over (T, a, b). L (n,7) logits, lum (n,), y (n,) in 0..12; bins (n,) optional -> one T per elevation bin (a, b shared)."""
    y = np.asarray(y)

    def nll(th):
        if bins is None:
            T, a, b = np.exp(th[0]), th[1], th[2]
            p = p13_from(L, lum, T, a, b, pw)
        else:
            a, b = th[3], th[4]
            p = np.zeros((len(y), 13))
            for k in range(3):
                m = bins == k
                if m.any():
                    p[m] = p13_from(L[m], lum[m], np.exp(th[k]), a, b, None if pw is None else pw[m])
        return -np.log(p[np.arange(len(y)), y]).mean()

    x0 = [np.log(init[0])] + [init[1], init[2]] if bins is None else [np.log(init[0])] * 3 + [init[1], init[2]]
    r = minimize(nll, x0, method="Nelder-Mead", options=dict(xatol=1e-3, fatol=1e-7, maxiter=2000))
    th = r.x
    if bins is None:
        return dict(T=float(np.exp(th[0])), a=float(th[1]), b=float(th[2]))
    return dict(T=1.0, Tbin=[float(np.exp(t)) for t in th[:3]], a=float(th[3]), b=float(th[4]))


def fit_recal(L, y, bins, T, alpha=1.0):
    """Confusion-style recalibration of the TYPE (7 classes incl. empty): per elevation bin, R[pred, true] = (count + alpha * identity-ish smoothing) row-normalised, where
    pred = argmax type of the model. y: 13-class labels (mapped to type 0..6). Returns (3,7,7). Used by posteriors() on the softmax distribution."""
    ty = np.where(np.asarray(y) == 0, 0, (np.asarray(y) - 1) % 6 + 1)
    pr = L.argmax(1)
    R = np.zeros((3, 7, 7))
    for k in range(3):
        m = bins == k
        for p, t in zip(pr[m], ty[m]):
            R[k, p, t] += 1
        R[k] += alpha * np.eye(7)  # smoothing toward 'prediction is right'
        R[k] /= R[k].sum(1, keepdims=True)
    return R


# ---------------------------------------------------------------- uncertainty
def uncertainty(post):
    """per-square dict of (n,) arrays: entropy (nats, 13-class), margin (p1 - p2), pmax, top (class), alt (most likely alternative class), p_alt, type_entropy
    (entropy of the piece TYPE distribution after summing colours), score = 1 - pmax (default ranking)."""
    p = np.asarray(post)
    o = np.argsort(-p, 1)
    n = len(p)
    p1, p2 = p[np.arange(n), o[:, 0]], p[np.arange(n), o[:, 1]]
    ent = -(p * np.log(np.clip(p, 1e-12, 1))).sum(1)
    pt = np.concatenate([p[:, :1], p[:, 1:7] + p[:, 7:]], 1)
    tent = -(pt * np.log(np.clip(pt, 1e-12, 1))).sum(1)
    return dict(entropy=ent, margin=p1 - p2, pmax=p1, top=o[:, 0], alt=o[:, 1], p_alt=p2, type_entropy=tent, score=1 - p1)


# ---------------------------------------------------------------- probe planning
def wrist_confusion(pred_y, true_y, alpha=0.5):
    """C[true, j] = P(wrist-look argmax = j | true class c), 13x13, Dirichlet-smoothed with `alpha` on the diagonal-heavy prior from the counts themselves."""
    C = np.full((13, 13), 0.0)
    for t, p in zip(true_y, pred_y):
        C[t, p] += 1
    C += alpha * np.eye(13) + 0.01
    return C / C.sum(1, keepdims=True)


def expected_gain(post, C):
    """(64,) expected increase of the probability of the right call from ONE wrist look with confusion C: sum_j max_c p(c) C[c,j] - max_c p(c)."""
    now = post.max(1)
    after = np.stack([(post * C[:, j][None, :]).max(1) for j in range(13)], 1).sum(1)
    return after - now


def plan_probes(post, budget, C=None, policy="eer", rng=None, truth=None, exclude_empty_confident=True):
    """Pick `budget` squares for the wrist camera. policy: 'eer' (expected error reduction, needs C), 'entropy', 'margin', 'pmax', 'random', 'oracle' (needs truth = (64,) labels:
    squares that are wrong first). Returns a list of square indices (a1 = 0)."""
    n = min(budget, 64)
    if n <= 0:
        return []
    if policy == "random":
        occ = np.where(post.argmax(1) > 0)[0]
        pool = occ if len(occ) >= n else np.arange(64)
        return list(rng.choice(pool, n, replace=False))
    if policy == "oracle":
        wrong = np.where(post.argmax(1) != truth)[0]
        rest = [s for s in np.argsort(post.max(1)) if s not in set(wrong)]
        return list(wrong[:n]) + rest[: max(0, n - len(wrong))]
    u = uncertainty(post)
    s = {"eer": lambda: expected_gain(post, C), "entropy": lambda: u["entropy"], "margin": lambda: -u["margin"], "pmax": lambda: u["score"]}[policy]()
    return list(np.argsort(-s)[:n])


# ---------------------------------------------------------------- fusion
def fuse(post_o, post_w, alpha=1.0, beta=1.0, prior=None):
    """Tempered Bayesian product of the overhead and the wrist posterior (both already contain the class prior, so it is divided out once per extra factor):
    p ~ p_o^alpha * p_w^beta / prior^(alpha + beta - 1). alpha = beta = 1: naive Bayes (independent looks). Rows may be (13,) or (n,13)."""
    prior = np.full(13, 1 / 13) if prior is None else prior
    lp = alpha * np.log(np.clip(post_o, 1e-9, 1)) + beta * np.log(np.clip(post_w, 1e-9, 1)) - (alpha + beta - 1) * np.log(prior)
    lp -= lp.max(-1, keepdims=True)
    p = np.exp(lp)
    return p / p.sum(-1, keepdims=True)


# ---------------------------------------------------------------- metrics
def ece(conf, correct, nb=15):
    """equal-mass-bin expected calibration error"""
    o = np.argsort(conf)
    e = 0.0
    for ch in np.array_split(o, nb):
        if len(ch):
            e += len(ch) / len(conf) * abs(conf[ch].mean() - correct[ch].mean())
    return float(e)


def fenit_groups(rs, thr=12):
    """game-sequence groups: connected components of photos whose labels differ on <= thr squares"""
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




def fit_colour_k(raws, init=8.0):
    """slope k of the embedding-cluster colour logistic by the NLL of the colour of the truly occupied squares (raws = list of dicts with type, lum, emb, y)"""
    S, W = [], []
    for r in raws:
        s, ok = colour_score(r["emb"], r["type"], r["lum"])
        if not ok:
            continue
        o = r["y"] > 0
        S.append(s[o])
        W.append((r["y"][o] <= 6).astype(float))
    S, W = np.concatenate(S), np.concatenate(W)

    def nll(k):
        p = np.clip(1 / (1 + np.exp(-k[0] * S)), 1e-9, 1 - 1e-9)
        return -(W * np.log(p) + (1 - W) * np.log(1 - p)).mean()

    return float(minimize(nll, [init], method="Nelder-Mead").x[0])


def stack(rs):
    """list of raw dicts -> stacked type logits (n,7), lum (n,), labels (n,), elevation bin (n,)"""
    return np.concatenate([r["type"] for r in rs]), np.concatenate([r["lum"] for r in rs]), np.concatenate([r["y"] for r in rs]).astype(int), np.concatenate([[ebin(r["elev"])] * 64 for r in rs])


def fit_full(rs, bins=False, init=(1.0, 4.0, 0.475)):
    """lum logistic first (fallback for one-sided boards), then the embedding colour slope k, then T (or per-bin T) with the colour fixed"""
    L, l, y, e = stack(rs)
    c0 = fit_calibration(L, l, y, init=init)
    c0["k"] = fit_colour_k(rs)
    pw = np.concatenate([pwhite(r, c0) for r in rs])
    c = fit_calibration(L, l, y, bins=e if bins else None, init=(c0["T"], c0["a"], c0["b"]), pw=pw)
    c["a"], c["b"], c["k"] = c0["a"], c0["b"], c0["k"]
    return c


