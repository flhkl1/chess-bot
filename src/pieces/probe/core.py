"""Wrist-probe core (issue #21): calibrated 13-class posteriors per square, uncertainty, probe planning, fusion. numpy only.
Classes: 0 = empty, 1-6 = PNBRQK (white), 7-12 = pnbrqk (black); squares in r*8+f order (a1 = 0).

  raw   = dict(type=(64,7) logits, lum=(64,), elev=float)   (from extract.py: the multiset ViT-S outputs)
  calib = dict(T=float, a=float, b=float, [Tbin={bin_edges, T list}], [recal=(7,7) matrix])  (fit_calibration)
  posteriors(raw, calib) -> (64,13);  uncertainty(post) -> dict;  plan_probes(post, budget, C) -> list of squares;  fuse(post_o, post_w, alpha, beta, prior) -> (64,13)"""
import numpy as np
from scipy.optimize import minimize

EDGES = (45.0, 60.0)  # elevation bins: <45, 45-60, >=60


def softmax(z):
    z = z - z.max(-1, keepdims=True)
    e = np.exp(z)
    return e / e.sum(-1, keepdims=True)


def ebin(elev):
    return int(np.searchsorted(EDGES, elev, side="right"))


def p13_from(logits, lum, T, a, b):
    """(n,7) type logits, (n,) lum -> (n,13) [P(empty), P(type) P(white), P(type) P(black)]"""
    pt = softmax(logits.astype(np.float64) / T)
    pw = 1 / (1 + np.exp(-a * (lum.astype(np.float64) - b)))
    out = np.concatenate([pt[:, :1], pt[:, 1:] * pw[:, None], pt[:, 1:] * (1 - pw)[:, None]], 1)
    return np.clip(out, 1e-9, 1) / np.clip(out, 1e-9, 1).sum(1, keepdims=True)


RAW_CALIB = dict(T=1.0, a=4.0, b=0.475)


def posteriors(raw, calib=RAW_CALIB):
    """(64,13) calibrated posterior. calib may carry per-elevation-bin temperatures `Tbin` (3 values, bins <45 / 45-60 / >=60 deg)
    and a type recalibration `recal` (3 bins x 7x7 row-stochastic: P(true type | predicted type)) applied to the type distribution."""
    T = calib["Tbin"][ebin(raw["elev"])] if "Tbin" in calib else calib["T"]
    if "recal" in calib:  # replace the type distribution with sum_pred p(pred) R[pred -> true] (confusion-style recalibration)
        pt = softmax(raw["type"].astype(np.float64) / T)
        pt = pt @ calib["recal"][ebin(raw["elev"])]
        lg = np.log(np.clip(pt, 1e-9, 1))
        return p13_from(lg, raw["lum"], 1.0, calib["a"], calib["b"])
    return p13_from(raw["type"], raw["lum"], T, calib["a"], calib["b"])


def fit_calibration(L, lum, y, bins=None, init=(1.0, 4.0, 0.475)):
    """Minimise the 13-class NLL over (T, a, b). L (n,7) logits, lum (n,), y (n,) in 0..12; bins (n,) optional -> one T per elevation bin (a, b shared)."""
    y = np.asarray(y)

    def nll(th):
        if bins is None:
            T, a, b = np.exp(th[0]), th[1], th[2]
            p = p13_from(L, lum, T, a, b)
        else:
            a, b = th[3], th[4]
            p = np.zeros((len(y), 13))
            for k in range(3):
                m = bins == k
                if m.any():
                    p[m] = p13_from(L[m], lum[m], np.exp(th[k]), a, b)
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
    """per-square dict of (64,) arrays: entropy (nats, 13-class), margin (p1 - p2), pmax, top (class), alt (most likely alternative class), p_alt, type_entropy
    (entropy of the piece TYPE distribution after summing colours), score = 1 - pmax (default ranking)."""
    p = np.asarray(post)
    o = np.argsort(-p, 1)
    p1, p2 = p[np.arange(64), o[:, 0]], p[np.arange(64), o[:, 1]]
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
