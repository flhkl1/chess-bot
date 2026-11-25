"""Metrics from a baseline_dump: exact boards, per-square error, ECE, lighting strata, selective-risk, gate number (Clopper-Pearson).
Strata thresholds are fixed a priori (gray median of the rectified board): dark<90, bright>170, lowcon p95-p5<90, else normal."""
import json, os, sys
import numpy as np
from scipy.stats import beta

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, ".."), os.path.join(HERE, "..", "real", "stress")]
from infer import decode_board

NAMES = ["empty", "P", "N", "B", "R", "Q", "K", "p", "n", "b", "r", "q", "k"]


def stratum(m):
    if m["med"] < 90:
        return "dark"
    if m["med"] > 170:
        return "bright"
    if m["p95"] - m["p5"] < 90:
        return "lowcon"
    return "normal"


def cp_upper(k, n, a=0.05):
    return float(beta.ppf(1 - a / 2, k + 1, n - k)) if n else float("nan")  # k failures of n, two-sided 95%


def softmax(x):
    e = np.exp(x - x.max(-1, keepdims=True))
    return e / e.sum(-1, keepdims=True)


def ece(conf, ok, bins=15):
    edges = np.linspace(0, 1, bins + 1)
    e, n = 0.0, len(conf)
    rel = []
    for lo, hi in zip(edges[:-1], edges[1:]):
        s = (conf > lo) & (conf <= hi)
        if s.any():
            e += s.sum() / n * abs(conf[s].mean() - ok[s].mean())
            rel.append((float(conf[s].mean()), float(ok[s].mean()), int(s.sum())))
    return float(e), rel


def decode_all(Z, prefix, rule="lum"):
    N = len(Z["type"])
    ar = np.arange(64)
    pred = np.zeros((N, 64), int)
    for i in range(N):
        o = {k: Z[prefix + k][i] for k in ("type", "emb", "lum", "occ")}
        if np.isnan(o["type"]).any():
            pred[i] = -1
            continue
        typ, side, occ, cl = decode_board(o, ar, "lum")
        if rule == "oracle":
            p1 = np.where(typ == 0, 0, typ + 6 * (cl == 1))
            p2 = np.where(typ == 0, 0, typ + 6 * (cl == 0))
            y = Z["_y"][i]
            pred[i] = p1 if (p1 != y).sum() <= (p2 != y).sum() else p2
        else:
            pred[i] = np.where(typ == 0, 0, typ + 6 * (side == 1))
    return pred


def summarize(Z, meta, prefix, rule, sel=None):
    pred = decode_all(Z, prefix, rule)
    Y = np.array([m["y"] for m in meta])
    valid = (pred[:, 0] >= 0)
    if sel is not None:
        valid &= sel
    if not valid.any():
        return None
    wrong = (pred != Y).sum(1)[valid]
    T = softmax(Z[prefix + "type"])[valid]
    ytype = np.where(Y[valid] <= 6, Y[valid], Y[valid] - 6)
    top = T.max(-1)
    ok_t = T.argmax(-1) == ytype
    e, rel = ece(top.ravel(), ok_t.ravel())
    score = np.exp(np.log(np.clip(top, 1e-9, 1)).sum(1))  # product of per-square top type probs
    ex = wrong == 0
    sure = score >= 0.99
    return {"n": int(valid.sum()), "exact_%": 100 * float(ex.mean()), "sq_err": float(wrong.sum() / (64 * valid.sum())), "mean_wrong": float(wrong.mean()),
            "type_ece": e, "n_sure(score>=.99)": int(sure.sum()), "sure_failures": int((sure & ~ex).sum()), "sure_fail_cp95_upper": cp_upper(int((sure & ~ex).sum()), int(sure.sum())),
            "reliability": rel}


if __name__ == "__main__":
    base = sys.argv[1]
    Z = dict(np.load(base + ".npz"))
    meta = json.load(open(base + ".meta.json"))
    Z["_y"] = np.array([m["y"] for m in meta])
    st = np.array([stratum(m) for m in meta])
    src = np.array([m["src"] for m in meta])
    out = {}
    for prefix, mode in (("", "GT corners"), ("det_", "BoardNet corners (rotation taken from GT)")):
        for rule in ("lum", "oracle"):
            for gname, groups in (("src", sorted(set(src))), ("stratum", sorted(set(st)))):
                for g in groups:
                    sel = (src == g) if gname == "src" else (st == g)
                    r = summarize(Z, meta, prefix, rule, sel)
                    if r:
                        out[f"{mode} | side={rule} | {gname}={g}"] = r
    out["strata_counts"] = {s: int((st == s).sum()) for s in set(st)}
    det = [m for m in meta if m["det_ok"]]
    out["detection"] = {"n": len(meta), "found": len(det), "within_0.25sq_%": 100 * float(np.mean([m["det_err_sq"] < 0.25 for m in det])) if det else None,
                         "per_src": {s: {"found": sum(1 for m in det if m["src"] == s), "n": sum(1 for m in meta if m["src"] == s),
                                         "ok_0.25sq": sum(1 for m in det if m["src"] == s and m["det_err_sq"] < 0.25)} for s in sorted(set(src))}}
    json.dump(out, open(base + ".report.json", "w"), indent=1)
    for k, v in out.items():
        if isinstance(v, dict) and "exact_%" in v:
            print(f"{k:90s} n={v['n']:4d} exact={v['exact_%']:5.1f}% sqerr={v['sq_err']:.4f} wrong/b={v['mean_wrong']:.2f} typeECE={v['type_ece']:.3f} sure={v['n_sure(score>=.99)']} fail={v['sure_failures']}")
    print(out["strata_counts"], out["detection"])
