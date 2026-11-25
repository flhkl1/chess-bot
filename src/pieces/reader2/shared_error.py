"""Shared-error floor between reads of the SAME physical squares by different cameras (percep-probe request, PR #175).
Input: GT class per paired square and argmax class per view (e.g. fixed = overhead/diagonal, wrist), plus optional bins.
  f        = P(all views wrong AND they give the same wrong class)      (the part more looks cannot remove)
  f_any    = P(all views wrong)                                         (upper bound on f)
  rho      = P(wrist wrong same class | fixed wrong)                    (what percep-probe's stop rule needs)
  cert64   = (1 - f_ub)^64, with f_ub the Clopper-Pearson 95% upper bound of f: the best board confidence certifiable from this
             many pairs, however many looks are fused. 99% needs f <= 1.6e-4, i.e. about 23,000 paired squares with ZERO shared
             errors (two-sided 95% CP upper bound ~3.69/n)."""
import numpy as np
from scipy.stats import beta


def cp_upper(k, n, alpha=0.05):
    return 1.0 if n == 0 else (1.0 if k >= n else float(beta.ppf(1 - alpha / 2, k + 1, n - k)))


def shared_error(y, a, b, groups=None):
    """y, a, b: (N,) int GT / view-A read / view-B read. groups (N,) optional block ids for a cluster-bootstrap bound.
    Returns dict. Squares of one board and boards of one session are correlated, so when groups are given the CI is a
    group-bootstrap one instead of the (optimistic) binomial one."""
    y, a, b = map(np.asarray, (y, a, b))
    wa, wb = a != y, b != y
    same = wa & wb & (a == b)
    n = len(y)
    out = {"n": int(n), "A_err": float(wa.mean()), "B_err": float(wb.mean()), "f_any": float((wa & wb).mean()), "f": float(same.mean()),
           "rho": float(same[wa].sum() / max(wa.sum(), 1)), "n_shared": int(same.sum())}
    out["f_cp95_upper"] = cp_upper(int(same.sum()), n)
    if groups is not None:
        g = np.asarray(groups)
        ug = np.unique(g)
        rng = np.random.default_rng(0)
        idx = {u: np.nonzero(g == u)[0] for u in ug}
        fs = []
        for _ in range(500):
            pick = rng.choice(ug, len(ug))
            sel = np.concatenate([idx[u] for u in pick])
            fs.append(same[sel].mean())
        out["f_groupboot95_upper"] = float(np.percentile(fs, 97.5))
    ub = max(out["f_cp95_upper"], out.get("f_groupboot95_upper", 0.0))
    out["f_upper_used"] = ub
    out["cert64_best_board_conf"] = float((1 - ub) ** 64)
    out["pairs_needed_for_99pct_with_zero_shared"] = int(np.ceil(3.69 / 1.6e-4))
    return out


def by(y, a, b, key, groups=None):
    """Same, per value of `key` (e.g. GT class, or wrist elevation bin). Returns {value: dict}."""
    key = np.asarray(key)
    return {str(k): shared_error(np.asarray(y)[key == k], np.asarray(a)[key == k], np.asarray(b)[key == k], None if groups is None else np.asarray(groups)[key == k]) for k in np.unique(key)}
