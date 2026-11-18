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
        for x in r:
            if "types" not in x:
                continue
            if "N" in x["types"] and "fit" in x:                 # the knight is scored as its ENVELOPE (body + head tip); idempotent for newer files
                lh = x["fit"]["head"][0]
                v = x["types"]["N"]
                for k in ("max_radius", "crown_radius"):
                    v["est"][k] = max(v["est"][k], lh)
                    v["err"][k] = v["est"][k] - v["gt"][k]
            recs.append(x)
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


def calibrate_sigma(recs, seed=0, n_split=20):
    """sigma_total(dim, type)^2 = sigma_fit^2 + b(dim, type)^2 with the floor b = RMS error (minus the fit sigma) on a random half of the scenes (the fit's own sigma
    is ~0.5 mm everywhere and says nothing about occlusion, segmentation edges or calibration). Checked on the other half, averaged over `n_split`
    random splits: coverage of the 1- and 2-sigma intervals. Returns dict(floors={dim: {type: b}} fitted on ALL scenes, test coverage, raw coverage)."""
    def cells(ids):
        c = {}
        for i in ids:
            for t, v in recs[i]["types"].items():
                if "sigma" not in v:
                    continue
                for d in DIMS:
                    c.setdefault((d, t), []).append((v["err"][d], v["sigma"][d]))
        return c

    def floors(c):
        return {k: float(np.sqrt(max(np.mean([e * e for e, _ in v]) - np.mean([s * s for _, s in v]), 0.0))) for k, v in c.items()}

    rng = np.random.default_rng(seed)
    cov = []
    for _ in range(n_split):
        idx = rng.permutation(len(recs))
        fl = floors(cells(idx[: len(idx) // 2]))
        for k, v in cells(idx[len(idx) // 2:]).items():
            if k not in fl:
                continue
            for e, s_ in v:
                z = e / np.hypot(s_, fl[k])
                cov.append((abs(z) < 1, abs(z) < 2, z * z, abs(z)))
    cov = np.array(cov, float)
    allc = cells(range(len(recs)))
    fl = floors(allc)
    raw = [abs(e) / max(s_, 1e-6) for v in allc.values() for e, s_ in v]
    out = dict(k95=float(np.percentile(cov[:, 3], 95)) if len(cov) else 2.0, floors={d: {t: fl[(d, t)] for t in "KQRBNP" if (d, t) in fl} for d in DIMS},
               test=dict(n=int(len(cov)), c1=float(cov[:, 0].mean()), c2=float(cov[:, 1].mean()), z_rms=float(np.sqrt(cov[:, 2].mean()))) if len(cov) else None,
               raw=dict(c1=float(np.mean(np.array(raw) < 1)), c2=float(np.mean(np.array(raw) < 2))))
    return out


def bias_table(recs, seed=0, n_split=20):
    """Mean error per (dimension, type) = the pipeline's systematic offset (tight colour masks, thin tops). Bias-corrected error on the held-out half
    (bias estimated on the other half, 20 random splits): median and 95th percentile of |error| after the correction."""
    cells = {}
    for r in recs:
        for t, v in r["types"].items():
            for d in DIMS:
                cells.setdefault((d, t), []).append(v["err"][d])
    full = {d: {t: float(np.mean(cells[(d, t)])) for t in "KQRBNP" if (d, t) in cells} for d in DIMS}
    rng = np.random.default_rng(seed)
    raw, cor = {}, {}
    for _ in range(n_split):
        idx = rng.permutation(len(recs))
        tr, te = idx[: len(idx) // 2], idx[len(idx) // 2:]
        for d in DIMS:
            for t in "KQRBNP":
                a = [recs[i]["types"][t]["err"][d] for i in tr if t in recs[i]["types"]]
                b = [recs[i]["types"][t]["err"][d] for i in te if t in recs[i]["types"]]
                if a and b:
                    raw.setdefault((d, t), []).extend(b)
                    cor.setdefault((d, t), []).extend([x - np.mean(a) for x in b])
    held = {f"{d}/{t}": dict(raw_median=pct(raw[(d, t)], 50), raw_p95=pct(raw[(d, t)], 95), corr_median=pct(cor[(d, t)], 50), corr_p95=pct(cor[(d, t)], 95)) for (d, t) in raw}
    return dict(bias=full, held_out=held)


def methods(recs):
    out = {}
    for t in "KQRBNP":
        A = [float(np.mean(list(v["A_height"].values()))) for r in recs if t in r["types"] for v in [r["types"][t]] if v["A_height"]]       # mean of the two views' estimates (no peeking at the truth)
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
                methods=methods(recs), bias=bias_table(recs) if len(recs) >= 4 else None)
    json.dump(summ, open(out / "summary.json", "w"), indent=1)
    lines = ["| dimension | type | n | median |err| mm | 95th pct mm | bias mm | target mm |", "|---|---|---|---|---|---|---|"]
    for (d, t), v in sorted(T.items()):
        tg = TARGET.get(d, {}).get(t, "")
        lines.append(f"| {d} | {t} | {v['n']} | {v['median']:.2f} | {v['p95']:.2f} | {v['bias']:+.2f} | {tg} |")
    (out / "table.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))
    print(json.dumps(summ["board"], indent=1))
    print(json.dumps(summ["sigma"], indent=1))
    if summ["sigma"]:
        json.dump(summ["sigma"]["floors"], open(out / "sigma_floors.json", "w"), indent=1)
    if summ["bias"]:
        json.dump(summ["bias"]["bias"], open(out / "bias.json", "w"), indent=1)


if __name__ == "__main__":
    main()
