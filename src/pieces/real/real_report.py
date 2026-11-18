# ruff: noqa: SIM115
"""Per-angle tables (with bootstrap CIs) from eval_chessred.py outputs on the ChessReD2K TEST split.

  python src/pieces/real/real_report.py results/pieces/real/report.json base=results/pieces/real/base/eval lao_elev=... lao_az=...
Per photo: 13-class per-square accuracy and all-64 with ground-truth corners and with detected corners (side rule `lum`),
corner error = max corner error in squares (board_rows.json). Groups: overall, elevation 10-deg bins, azimuth 45-deg bins, and
the leave-angles-out test subsets (elev >= 45, >= 48, Black half) plus their in-distribution complements.
"""

import json
import os
import pickle
import sys

import numpy as np

sys.path[:0] = ["src/data", "src/board"]
from chessred import ChessReD

ds = ChessReD("data/chessred")
ang = {a["iid"]: a for a in json.load(open("results/pieces/real/chessred2k_angles.json"))}
test = sorted(set(ds.split_ids("chessred2k/test")) & set(ds.corners))
Y = {i: ds.labels(i) for i in test}
rng = np.random.default_rng(0)


def per_photo(evdir):
    P = pickle.load(open(os.path.join(evdir, "preds.pkl"), "rb"))
    rows = {r["id"]: r for r in json.load(open(os.path.join(evdir, "board_rows.json")))}
    out = {}
    for i in test:
        r = {"corner_err": rows[i]["err_sq"]}
        for tag in ("gt", "det"):
            if i in P.get((tag, "lum"), {}):
                typ, side = P[(tag, "lum")][i]
                p = np.where(typ == 0, 0, typ + 6 * (side == 1))
                ok = p == Y[i]
                r[f"acc_{tag}"], r[f"all64_{tag}"] = float(ok.mean()), float(ok.all())
            else:
                r[f"acc_{tag}"] = r[f"all64_{tag}"] = np.nan
        out[i] = r
    return out


def summarize(pp, ids):
    keys = ["acc_gt", "all64_gt", "acc_det", "all64_det"]
    res = {"n": len(ids)}
    if not ids:
        return res
    A = {k: np.array([pp[i][k] for i in ids], float) for k in keys}
    ce = np.array([pp[i]["corner_err"] for i in ids], float)
    ce = np.where(np.isfinite(ce), ce, 99.0)
    B = [rng.integers(0, len(ids), len(ids)) for _ in range(1000)]

    def ci(v, f=np.nanmean):
        return [float(np.percentile([f(v[b]) for b in B], 2.5)), float(np.percentile([f(v[b]) for b in B], 97.5))]

    for k in keys:
        res[k] = float(np.nanmean(A[k]))
        res[k + "_ci"] = ci(A[k])
    res["corner_med"] = float(np.median(ce))
    res["corner_med_ci"] = ci(ce, np.median)
    res["corner_le0.1"] = float((ce <= 0.1).mean())
    res["corner_le0.25"] = float((ce <= 0.25).mean())
    return res


def groups():
    g = {"all test": test}
    for lo in range(10, 80, 10):
        g[f"elev {lo}-{lo + 10}"] = [i for i in test if lo <= ang[i]["elev"] < lo + 10]
    for lo in range(0, 360, 45):
        g[f"az {lo}-{lo + 45}"] = [i for i in test if lo <= ang[i]["az"] < lo + 45]
    g["elev >= 45"] = [i for i in test if ang[i]["elev"] >= 45]
    g["elev >= 48"] = [i for i in test if ang[i]["elev"] >= 48]
    g["elev < 45"] = [i for i in test if ang[i]["elev"] < 45]
    g["Black half (az 90-270)"] = [i for i in test if 90 <= ang[i]["az"] < 270]
    g["White half (az <90 or >=270)"] = [i for i in test if not (90 <= ang[i]["az"] < 270)]
    return g


def fmt(r, k):
    if r["n"] == 0:
        return "-"
    v, (lo, hi) = r[k], r[k + "_ci"]
    return f"{100 * v:.1f} ({100 * lo:.1f}-{100 * hi:.1f})"


if __name__ == "__main__":
    out = sys.argv[1]
    runs = dict(a.split("=") for a in sys.argv[2:])
    res = {}
    for name, d in runs.items():
        pp = per_photo(d)
        res[name] = {gname: summarize(pp, ids) for gname, ids in groups().items()}
    json.dump(res, open(out, "w"), indent=1)
    for name, tab in res.items():
        print(f"\n### {name}\n| group | n | acc GT corners | all-64 GT | acc detected | all-64 detected | corner err median (sq) | corners <=0.1 sq | <=0.25 sq |\n|---|---|---|---|---|---|---|---|---|")
        for gname, r in tab.items():
            if r["n"] == 0:
                continue
            flag = " (n<15)" if r["n"] < 15 else ""
            print(f"| {gname}{flag} | {r['n']} | {fmt(r, 'acc_gt')} | {fmt(r, 'all64_gt')} | {fmt(r, 'acc_det')} | {fmt(r, 'all64_det')} | {r['corner_med']:.3f} ({r['corner_med_ci'][0]:.3f}-{r['corner_med_ci'][1]:.3f}) | {100 * r['corner_le0.1']:.0f}% | {100 * r['corner_le0.25']:.0f}% |")
