"""Statistics shared by the scorers: squares / pieces / exact boards with 95% bootstrap CIs, per class, per elevation and azimuth bin, paired deltas against the ViT-S."""
import numpy as np

import ycommon as Y

AZ_BINS = [(0, 15), (15, 30), (30, 45.01)]


def fold_az(az):
    m = az % 90
    return min(m, 90 - m)


def per_photo(rows, key="pred"):
    """arrays per photo: ok squares, occupied squares, ok occupied squares, exact"""
    ok = np.array([int((np.asarray(r["y"]) == np.asarray(r[key])).sum()) for r in rows])
    occ = np.array([int((np.asarray(r["y"]) > 0).sum()) for r in rows])
    okp = np.array([int(((np.asarray(r["y"]) == np.asarray(r[key])) & (np.asarray(r["y"]) > 0)).sum()) for r in rows])
    return ok, occ, okp, (ok == 64).astype(float)


def summarize(rows, key="pred", seed=0, nb=1000):
    if not rows:
        return {"n": 0}
    rng = np.random.default_rng(seed)
    ok, occ, okp, ex = per_photo(rows, key)
    B = [rng.integers(0, len(rows), len(rows)) for _ in range(nb)]

    def ci(fn):
        v = [fn(b) for b in B]
        return [round(float(np.percentile(v, 2.5)), 2), round(float(np.percentile(v, 97.5)), 2)]

    sq = lambda b: 100 * ok[b].sum() / (64 * len(b))  # noqa: E731
    pc = lambda b: 100 * okp[b].sum() / max(occ[b].sum(), 1)  # noqa: E731
    exf = lambda b: 100 * ex[b].mean()  # noqa: E731
    all_ = np.arange(len(rows))
    return {"n": len(rows), "squares": round(sq(all_), 2), "squares_ci": ci(sq), "pieces": round(pc(all_), 2), "pieces_ci": ci(pc), "exact": round(exf(all_), 2), "exact_ci": ci(exf), "wrong_per_board": round(float(64 - ok.mean()), 2)}


def per_class(rows, key="pred"):
    Yv = np.concatenate([np.asarray(r["y"]) for r in rows])
    P = np.concatenate([np.asarray(r[key]) for r in rows])
    out = {}
    for c in range(13):
        ny, npred = int((Yv == c).sum()), int((P == c).sum())
        tp = int(((Yv == c) & (P == c)).sum())
        out[Y.NAMES[c]] = {"n": ny, "recall": round(100 * tp / max(ny, 1), 1), "precision": round(100 * tp / max(npred, 1), 1)}
    return out


def by_bins(rows, key="pred"):
    out = {"elev": {}, "az": {}}
    for lo, hi in Y.ELEV_BINS:
        s = summarize([r for r in rows if r.get("elev") is not None and lo <= r["elev"] < hi], key)
        if s["n"]:
            out["elev"][f"{lo}-{min(hi, 90)}"] = s
    for lo, hi in AZ_BINS:
        s = summarize([r for r in rows if r.get("az") is not None and lo <= fold_az(r["az"]) < hi], key)
        if s["n"]:
            out["az"][f"{lo}-{min(hi, 45)}"] = s
    return out


def full_report(rows, key="pred"):
    return {"all": summarize(rows, key), "per_class": per_class(rows, key) if rows else {}, **by_bins(rows, key)}


def paired(rows_a, rows_b, key_a="pred", key_b="pred", seed=0, nb=1000):
    """paired bootstrap of (A - B) over the SAME photos (matched by id): squares %, pieces %, exact %-points."""
    ib = {r["id"]: r for r in rows_b}
    ra = [r for r in rows_a if r["id"] in ib]
    rb = [ib[r["id"]] for r in ra]
    if not ra:
        return None
    oka, occ, okpa, exa = per_photo(ra, key_a)
    okb, _, okpb, exb = per_photo(rb, key_b)
    rng = np.random.default_rng(seed)
    B = [rng.integers(0, len(ra), len(ra)) for _ in range(nb)]
    out = {"n": len(ra)}
    for name, fa, fb in (("squares", lambda b: 100 * oka[b].sum() / (64 * len(b)), lambda b: 100 * okb[b].sum() / (64 * len(b))), ("pieces", lambda b: 100 * okpa[b].sum() / max(occ[b].sum(), 1), lambda b: 100 * okpb[b].sum() / max(occ[b].sum(), 1)),
                         ("exact", lambda b: 100 * exa[b].mean(), lambda b: 100 * exb[b].mean())):
        allb = np.arange(len(ra))
        d = [fa(b) - fb(b) for b in B]
        out[name] = {"delta": round(fa(allb) - fb(allb), 2), "ci": [round(float(np.percentile(d, 2.5)), 2), round(float(np.percentile(d, 97.5)), 2)]}
    return out


# ---- corners ----
def corner_err(c, gt, oriented):
    """max corner error in squares on the board plane of the TRUE corners; oriented=False: minimum over the 4 cyclic rolls (orientation-free)."""
    import cv2

    from data import order_ccw_visual  # noqa: F401

    g = np.asarray(gt, np.float32)
    H = cv2.getPerspectiveTransform(g, Y.OUTER)
    c = np.asarray(c, np.float32)

    def e(cc):
        return float(np.linalg.norm(cv2.perspectiveTransform(cc.reshape(-1, 1, 2).astype(np.float32), H).reshape(-1, 2) - Y.OUTER, axis=1).max())

    if oriented:
        return e(c)
    return min(e(np.roll(c, -k, axis=0)) for k in range(4))


def corner_stats(errs):
    """errs: list of float, np.inf where no board was found"""
    e = np.asarray(errs, float)
    return {"n": len(e), "no_board": int(np.isinf(e).sum()), "fail_gt0.5": round(100 * float((e > 0.5).mean()), 1), "le0.1": round(100 * float((e <= 0.1).mean()), 1), "le0.25": round(100 * float((e <= 0.25).mean()), 1), "le0.5": round(100 * float((e <= 0.5).mean()), 1),
            "median_found": round(float(np.median(e[np.isfinite(e)])), 3) if np.isfinite(e).any() else None}
