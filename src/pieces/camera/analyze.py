"""Aggregate a sweep dir into a table: python analyze.py SWEEP_DIR OUT.csv [arm.json]"""
import csv
import json
import sys
from pathlib import Path

import numpy as np


def boot_ci(per_pos_stat, n=300, seed=0):
    """95% CI over positions (resampling positions) of a mean of per-position values."""
    rng = np.random.default_rng(seed)
    v = np.asarray(per_pos_stat)
    m = [v[rng.integers(0, len(v), len(v))].mean() for _ in range(n)]
    return float(np.percentile(m, 2.5)), float(np.percentile(m, 97.5))


def summarize(npz):
    d = np.load(npz)
    vis, head, base, pos = d["vis"], d["head"], d["base"], d["pos"]
    lost = (head < 0.5) | (base < 0.5)
    s = dict(n_pieces=len(vis), vis_mean=float(vis.mean()), lt50=float((vis < 0.5).mean()), lt80=float((vis < 0.8).mean()),
             head_lt50=float((head < 0.5).mean()), base_lt50=float((base < 0.5).mean()), lost=float(lost.mean()),
             head_mean=float(head.mean()))
    np_ = pos.max() + 1
    num = np.bincount(pos, weights=lost.astype(float), minlength=np_)
    den = np.bincount(pos, minlength=np_).astype(float)
    rng = np.random.default_rng(0)
    bs = []
    for _ in range(300):
        i = rng.integers(0, np_, np_)
        bs.append(num[i].sum() / den[i].sum())
    s["lost_lo"], s["lost_hi"] = float(np.percentile(bs, 2.5)), float(np.percentile(bs, 97.5))
    for t, nm in enumerate("PNBRQK"):
        m = d["type"] == t
        s[f"lost_{nm}"] = float(lost[m].mean()) if m.any() else float("nan")
    return s


if __name__ == "__main__":
    sweep, out = Path(sys.argv[1]), sys.argv[2]
    arm = json.load(open(sys.argv[3])) if len(sys.argv) > 3 else {}
    rows = []
    for l in open(sweep / "index.jsonl"):
        g = json.loads(l)
        g.update(summarize(sweep / (g["name"] + ".npz")))
        a = arm.get(g["name"])
        if a:
            for p in ("READY", "AWAY", "HOME"):
                g[f"arm_{p}_sq_gt50"] = a[p]["sq_hidden_gt50"]
                g[f"arm_{p}_piece_gt50"] = a[p].get("piece_arm_hidden_gt50")
                g[f"lens_to_{p}"] = a[p]["lens_to_arm_mm"]
            g["lens_to_swept"] = a["lens_to_swept_mm"]
        g.pop("lens_xyz", None)
        rows.append(g)
    rows.sort(key=lambda r: (r["elev"], r["az"]))
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(out, "w", newline="") as fh:
        w = csv.DictWriter(fh, keys)
        w.writeheader()
        w.writerows(rows)
    print(len(rows), "rows")
