# ruff: noqa: SIM115
"""T1 report from chessq_<tag>.json: squares %, exact boards, mean wrong squares (95% bootstrap CI over photos), per-class recall, by chess_set_type and markers.
  python chessq_report.py <tag> [<tag2> ...]"""
import json
import sys
from collections import defaultdict

import numpy as np

R = "results/pieces/real/stress"
rng = np.random.default_rng(0)
NAMES = ["empty", "P", "N", "B", "R", "Q", "K", "p", "n", "b", "r", "q", "k"]


def stats(rs, ori):
    if not rs:
        return None
    w = np.array([64 - int((np.array(r["pred_" + ori]) == np.array(r["y"])).sum()) if r["detected"] else 64 for r in rs])
    B = [rng.integers(0, len(w), len(w)) for _ in range(1000)]
    ci = lambda f: [float(np.percentile([f(w[b]) for b in B], 2.5)), float(np.percentile([f(w[b]) for b in B], 97.5))]  # noqa: E731
    return {"n": len(rs), "squares": float(100 * (1 - w.mean() / 64)), "squares_ci": [100 * (1 - c / 64) for c in ci(np.mean)[::-1]], "exact": int((w == 0).sum()),
            "exact_pct": float(100 * (w == 0).mean()), "mean_wrong": float(w.mean()), "mean_wrong_ci": ci(np.mean)}


out = {}
for tag in sys.argv[1:]:
    rows = json.load(open(f"{R}/chessq_{tag}.json"))
    out[tag] = {}
    for sc in ("auto", "verified"):
        rs_all = [r for r in rows if r["scenario"] == sc]
        rs = rs_all if sc == "auto" else [r for r in rs_all if r["detected"]]  # verified: only the photos with verified corners
        for ori in ("auto", "best"):
            s = stats(rs, ori)
            out[tag][f"{sc}|{ori}"] = s
            print(f"[{tag}] corners={sc:8s} orientation={ori:5s} n={s['n']:2d} squares {s['squares']:.1f}% (CI {s['squares_ci'][0]:.1f}-{s['squares_ci'][1]:.1f}) exact {s['exact']}/{s['n']} mean wrong {s['mean_wrong']:.2f} (CI {s['mean_wrong_ci'][0]:.1f}-{s['mean_wrong_ci'][1]:.1f})")
        if sc == "verified":
            for ori in ("auto", "best"):
                det = [r for r in rs if r["detected"]]
                ka = np.mean([r["k_auto"] == r["k_best"] for r in det])
            print(f"   orientation rule agrees with best-of-4 on {100 * ka:.0f}% of verified photos")
            # per class recall (verified, orientation best and auto)
            for ori in ("auto", "best"):
                cm = np.zeros((13, 13), int)
                for r in rs:
                    if r["detected"]:
                        for t, p in zip(r["y"], r["pred_" + ori], strict=True):
                            cm[t, p] += 1
                rec = {NAMES[c]: round(100 * cm[c, c] / max(cm[c].sum(), 1), 1) for c in range(13)}
                print(f"   per-class recall (verified, orient {ori}):", rec)
                out[tag][f"recall|{ori}"] = rec
            for key in ("set", "markers"):
                grp = defaultdict(list)
                for r in rs:
                    grp[r[key]].append(r)
                print(f"   by {key} (verified, orient auto):", {g: (len(v), round(stats(v, "auto")["squares"], 1), stats(v, "auto")["exact"]) for g, v in sorted(grp.items())})
                out[tag][f"by_{key}"] = {g: stats(v, "auto") for g, v in grp.items()}
json.dump(out, open(f"{R}/chessq_report_{'_'.join(sys.argv[1:])}.json", "w"), indent=1)
