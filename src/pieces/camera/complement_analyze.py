"""Rank diagonal-camera placements by how well they complement the fixed overhead camera.
python complement_analyze.py COMP.npz OUT.json   (prints a table; writes per-placement scores)
Reliability of camera c on a square: r = inframe * (1 - arm hides) * P(piece >=50% visible and head >=50% visible) * A(local elevation),
A = measured accuracy curve of the current model on unseen sets (acc_curve.acc_at) at the elevation of the camera seen from the square.
Fusion objective J = mean over the 64 squares of max(r_overhead, r_diag); gain = J - J_overhead_alone."""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from acc_curve import acc_at


def rel(d, k):
    vis = d[f"{k}/visok"].copy()
    vis[np.isnan(vis)] = np.nanmean(vis)
    return d[f"{k}/inframe"] * (1 - d[f"{k}/arm_ready"]) * vis * acc_at(d[f"{k}/elev_loc"])


def load(paths):
    """Merge several complement.py outputs (same board); later files add keys, the overhead entry comes from the first."""
    D = {}
    for p in ([paths] if isinstance(paths, (str, Path)) else paths):
        z = np.load(p, allow_pickle=False)
        for k in z.files:
            D.setdefault(k, z[k])
    return D


def analyse(path):
    d = load(path)
    meta = json.loads(str(d["meta"]))
    keys = sorted({k.split("/")[0] for k in d if "/" in k})
    ro = rel(d, "overhead_0_0")
    out = dict(meta=meta, overhead=dict(J=float(ro.mean()), inframe=float(d["overhead_0_0/inframe"].mean()), px=float(d["overhead_0_0/pxsq"].mean())), diag={})
    for k in keys:
        if not k.startswith("diag"):
            continue
        rd = rel(d, k)
        rf = np.maximum(ro, rd)
        out["diag"][k] = dict(J=float(rf.mean()), gain=float(rf.mean() - ro.mean()), Jd=float(rd.mean()), cover70=float((rf >= 0.7).mean()),
                              both60=float(((ro >= 0.6) & (rd >= 0.6)).mean()), inframe=float(d[f"{k}/inframe"].mean()),
                              arm_ready=float((d[f"{k}/arm_ready"] > 0.5).mean()), arm_home=float((d[f"{k}/arm_home"] > 0.5).mean()),
                              lens=[float(x) for x in d[f"{k}/lens"]], tilt=float(d[f"{k}/tilt"]), elev=float(d[f"{k}/elev_pose"]), az=float(d[f"{k}/az_pose"]),
                              lens_clear=float(d[f"{k}/lens_clear"]), pole_clear=float(d[f"{k}/pole_clear"]), px=float(d[f"{k}/pxsq"].mean()),
                              visok=float(np.nanmean(d[f"{k}/visok"])), corners=d[f"{k}/corners"].tolist())
    return out


if __name__ == "__main__":
    o = analyse(sys.argv[1].split(","))
    json.dump(o, open(sys.argv[2], "w"), indent=1)
    print(o["meta"], "overhead alone J=%.3f inframe %.2f px/sq %.0f" % (o["overhead"]["J"], o["overhead"]["inframe"], o["overhead"]["px"]))
    rows = sorted(o["diag"].items(), key=lambda kv: -kv[1]["J"])
    for k, v in rows[:12]:
        print(f"{k:14s} J {v['J']:.3f} gain {v['gain']:+.3f} cover70 {v['cover70']:.2f} both60 {v['both60']:.2f} inframe {v['inframe']:.2f} armR {v['arm_ready']:.2f} lens {np.round(v['lens']).astype(int).tolist()} clear {v['lens_clear']:.0f}/{v['pole_clear']:.0f}")
