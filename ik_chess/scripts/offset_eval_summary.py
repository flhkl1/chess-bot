"""cb-rix3: summarise scorecard rows of the three pre-registered planners (docs/OFFSET_AWARE_PREREG.md).
    python offset_eval_summary.py DIR [DIR ...]  [--out report.md]
Per (arm, planner): moves, knocks, success, minimum neighbour clearance, placement error at rest, simulated time, j'adoubes (needed / spurious), with 95 % CIs
(Wilson for rates; bootstrap over (game, seed) units for medians). Paired differences between planners on the units both completed."""
import argparse, json, sys
from collections import defaultdict
from pathlib import Path

import numpy as np

TRIGGER_FRAC = 0.10
SQUARE_MM = {"stock": 27.25, "long": 57.0}


def wilson(k, n, z=1.96):
    if n == 0:
        return (float("nan"), float("nan"))
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (max(0.0, c - h), min(1.0, c + h))


def boot_ci(x, f=np.median, n=2000, seed=0):
    x = np.asarray(x, float)
    x = x[np.isfinite(x)]
    if len(x) == 0:
        return (float("nan"), float("nan"), float("nan"))
    r = np.random.default_rng(seed)
    b = [f(r.choice(x, len(x))) for _ in range(n)]
    return (float(f(x)), float(np.percentile(b, 2.5)), float(np.percentile(b, 97.5)))


def load(dirs):
    rows = []
    for d in dirs:
        p = Path(d) / "rows.jsonl" if Path(d).is_dir() else Path(d)
        for x in p.read_text().splitlines():
            if x.strip():
                r = json.loads(x)
                if r.get("ply", 0) > 0:
                    rows.append(r)
    return rows


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("dirs", nargs="+")
    ap.add_argument("--out", default=None)
    a = ap.parse_args(argv)
    rows = load(a.dirs)
    cells = defaultdict(list)
    for r in rows:
        k = r["key"]
        cells[(k["arm"], k.get("planner", "oracle"))].append(r)
    out = ["| arm | planner | moves | success (95% CI) | knocks | min nb clearance mm (med [CI]) | placement err mm (med [CI]) | within 3.5 mm | sim s/move | j'adoubes (needed/spurious) | 3/N knock bound |", "|" + "---|" * 11]
    per_unit = defaultdict(dict)
    for (arm, pl), rs in sorted(cells.items()):
        n = len(rs)
        ok = sum(r["outcome"] in ("clean", "ok_retry") for r in rs)
        okv = sum(r["outcome"] in ("clean", "ok_retry", "ok_violation") for r in rs)
        knocks = sum(r["violations"].get("displaced", 0) for r in rs)
        nb = [r["neighbour_min_mm"] for r in rs if r.get("neighbour_min_mm") is not None]
        err = [r["err_mm"] for r in rs if r.get("err_mm") is not None]
        tm = [r["sim_s"] for r in rs]
        trig = TRIGGER_FRAC * SQUARE_MM[arm]
        adj = [x for r in rs for x in r.get("adjusts", [])]
        needed = sum(1 for x in adj if (x.get("before_mm") or 0) >= trig)
        lo, hi = wilson(ok, n)
        m, l, h = boot_ci(nb)
        em, el, eh = boot_ci(err)
        w35 = sum(e <= 3.5 for e in err) / max(len(err), 1)
        out.append(f"| {arm} | {pl} | {n} | {ok / n:.1%} [{lo:.1%}, {hi:.1%}] (violation-free; incl. ok_violation {okv / n:.1%}) | {knocks} | {m:.1f} [{l:.1f}, {h:.1f}] | {em:.2f} [{el:.2f}, {eh:.2f}] | {w35:.0%} | {np.mean(tm):.1f} | {len(adj)} ({needed}/{len(adj) - needed}) | {3 / n:.3f} |")
        for r in rs:
            k = r["key"]
            per_unit[(arm, k["game"], k["seed"], r["ply"])][pl] = r
    out += ["", "Paired differences on moves both planners attempted (placement error mm, planner A minus planner B; bootstrap 95% CI over moves):", ""]
    for arm in sorted({k[0] for k in per_unit}):
        for A, B in (("centres", "offset"), ("offset", "jadoube"), ("centres", "jadoube")):
            d = [u[A]["err_mm"] - u[B]["err_mm"] for k, u in per_unit.items() if k[0] == arm and A in u and B in u and u[A].get("err_mm") is not None and u[B].get("err_mm") is not None]
            if d:
                m, l, h = boot_ci(d, np.mean)
                out.append(f"- {arm}: {A} - {B}: {m:+.2f} mm [{l:+.2f}, {h:+.2f}] (n={len(d)})")
    text = "\n".join(out)
    print(text)
    if a.out:
        Path(a.out).write_text(text + "\n")


if __name__ == "__main__":
    main()
