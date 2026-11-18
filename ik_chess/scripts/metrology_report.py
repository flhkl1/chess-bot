"""Aggregate metrology_eval.py outputs: error per dimension (median / 95th percentile of |error|), uncertainty calibration (z-scores, coverage,
sigma inflation fitted on one half of the cases and checked on the other), method comparison (A, B, joint fit), and the summary figures.
python metrology_report.py OUTDIR EVAL.json [EVAL.json ...]      (CPU only; matplotlib)"""
import json
import sys
from pathlib import Path

import numpy as np

DIMS = ("height", "base_radius", "max_radius", "crown_radius")
TARGET = {"height": {"K": 3.0}, "crown_radius": {"K": 1.0, "Q": 1.0}}       # mm, from the IK agent's castling analysis (motion.py margins)


def load(files):
    recs = []
    for f in files:
        r = json.load(open(f))
        recs += [x for x in r if "types" in x]
    return recs


def pct(x, q):
    return float(np.percentile(np.abs(x), q)) if len(x) else float("nan")


def table(recs):
    out = {}
    for d in DIMS:
        for t in "KQRBNP":
            e = [r["types"][t]["err"][d] for r in recs if t in r["types"]]
            if e:
                out[(d, t)] = dict(n=len(e), median=pct(e, 50), p95=pct(e, 95), bias=float(np.mean(e)))
    return out


def board_table(recs):
    out = {}
    for k in ("square_err", "border_err", "thickness_err", "z_err", "a1_err", "z_two_view_err"):
        e = [r["board"][k] for r in recs if r["board"].get(k) is not None and np.isfinite(r["board"][k])]
        out[k] = dict(n=len(e), median=pct(e, 50), p95=pct(e, 95))
    out["border_missing"] = sum(1 for r in recs if r["board"].get("border_err") is None)
    return out


def calibrate_sigma(recs, seed=0):
    """Fit sigma_total^2 = (a sigma_fit)^2 + b^2 on a random half of the cases (least squares on e^2 vs sigma^2), report coverage of the
    1-, 2-sigma intervals on the other half. Returns dict(a, b, train, test)."""
    rng = np.random.default_rng(seed)
    idx = np.arange(len(recs))
    rng.shuffle(idx)
    tr, te = idx[: len(idx) // 2], idx[len(idx) // 2:]

    def pairs(ids):
        E, S = [], []
        for i in ids:
            for t, v in recs[i]["types"].items():
                if "sigma" not in v:
                    continue
                for d in DIMS:
                    E.append(v["err"][d])
                    S.append(v["sigma"][d])
        return np.array(E), np.array(S)

    Et, St = pairs(tr)
    # model e^2 ~ a^2 s^2 + b^2 with s the CURRENT sigma (already contains a0, b0 = the defaults); solve by linear least squares on [s^2, 1]
    A = np.c_[St ** 2, np.ones_like(St)]
    coef, *_ = np.linalg.lstsq(A, Et ** 2, rcond=None)
    a2, b2 = max(coef[0], 0.0), max(coef[1], 0.0)

    def cover(E, S):
        s = np.sqrt(a2 * S ** 2 + b2)
        z = E / s
        return dict(n=int(len(E)), c1=float(np.mean(np.abs(z) < 1)), c2=float(np.mean(np.abs(z) < 2)), z_rms=float(np.sqrt(np.mean(z ** 2))))

    Ee, Se = pairs(te)
    return dict(scale=float(np.sqrt(a2)), floor_mm=float(np.sqrt(b2)), train=cover(Et, St), test=cover(Ee, Se),
                raw_test=dict(c1=float(np.mean(np.abs(Ee / np.maximum(Se, 1e-6)) < 1)), c2=float(np.mean(np.abs(Ee / np.maximum(Se, 1e-6)) < 2))))


def methods(recs):
    out = {}
    for t in "KQRBNP":
        A = [min(v["A_height"].values(), key=abs) for r in recs if t in r["types"] for v in [r["types"][t]] if v["A_height"]]
        B = [r["types"][t]["B_height_err"] for r in recs if t in r["types"] and r["types"][t]["B_height_err"] is not None]
        M = [r["types"][t]["err"]["height"] for r in recs if t in r["types"]]
        out[t] = dict(A_median=pct(A, 50), A_p95=pct(A, 95), B_median=pct(B, 50), B_p95=pct(B, 95), M_median=pct(M, 50), M_p95=pct(M, 95))
    return out


def main():
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    recs = load(sys.argv[2:])
    T = table(recs)
    summ = dict(n_cases=len(recs), dims={f"{d}/{t}": v for (d, t), v in T.items()}, board=board_table(recs), sigma=calibrate_sigma(recs) if len(recs) >= 4 else None,
                methods=methods(recs))
    json.dump(summ, open(out / "summary.json", "w"), indent=1)
    lines = ["| dimension | type | n | median |err| mm | 95th pct mm | bias mm | target mm |", "|---|---|---|---|---|---|---|"]
    for (d, t), v in sorted(T.items()):
        tg = TARGET.get(d, {}).get(t, "")
        lines.append(f"| {d} | {t} | {v['n']} | {v['median']:.2f} | {v['p95']:.2f} | {v['bias']:+.2f} | {tg} |")
    (out / "table.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))
    print(json.dumps(summ["board"], indent=1))
    print(json.dumps(summ["sigma"], indent=1))


if __name__ == "__main__":
    main()
