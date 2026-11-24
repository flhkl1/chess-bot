"""Shared pieces of the servo-model fit (#189): the logged-run dataset, the live guard's high-passed deviation computed the way replay.py does it, and the fit-quality metrics.
The guard quantity (replay.py, `_stream`): per plan, ref = command - (command - measured at the plan's first tick); e = measured - ref; ema over the plan's ticks (time constant 1 s); hp = max over the TCP and
distal geoms of |points(ref + e - ema) - points(ref)|, mm."""
from __future__ import annotations
import json
from pathlib import Path
import numpy as np

STALL_RUN = "20261121_130855"


def load_dataset(npz, runs_dir):
    """-> {run: dict(t, cmd, meas, gc, gm, tcp_m, plan_t=[start times of the plans], plan_names)}"""
    D = np.load(npz)
    runs = sorted({k.split("/")[0] for k in D.files})
    out = {}
    for r in runs:
        ev = [json.loads(l) for l in open(Path(runs_dir) / r / "events.jsonl")]
        pl = [e for e in ev if e.get("event") == "plan" and e.get("ok")]
        out[r] = dict(t=D[r + "/t"], cmd=D[r + "/cmd"], meas=D[r + "/meas"], gc=D[r + "/gc"], gm=D[r + "/gm"], tcp_m=D[r + "/tcp_m"],
                      plan_t=[e["t"] for e in pl], plan_names=[e["name"] for e in pl], plan_ticks=[e.get("ticks") for e in pl])
    return out


def plan_slices(run):
    """[(name, i0, i1)] row ranges of the plans of a run (a plan starts at the first row at or after its event time)."""
    t = run["t"]
    starts = [int(np.searchsorted(t, pt - 0.03)) for pt in run["plan_t"]]
    if not starts:
        starts = [0]; names = ["all"]
    else:
        names = run["plan_names"]
    ends = starts[1:] + [len(t)]
    return [(n, a, b) for n, a, b in zip(names, starts, ends) if b - a >= 3]


def hp_mm(points_of, ref, e, t, T=1.0, every=1):
    """High-passed deviation per row (mm), replay.py's EMA with a time-based step k = dt / (T + dt)."""
    n = len(ref)
    ema = e[0].copy()
    out = np.full(n, np.nan)
    p_ref_cache = None
    for i in range(n):
        if i:
            dt = min(float(t[i] - t[i - 1]), 0.5)
            ema = ema + dt / (T + dt) * (e[i] - ema)
        if i % every == 0:
            out[i] = 1000.0 * np.linalg.norm(points_of(ref[i] + (e[i] - ema)) - points_of(ref[i]), axis=1).max()
    return out


def guard_series(points_of, run, pred_meas_fn, T=1.0, every=1):
    """Per plan segment of a run: (rows index array, measured hp mm, predicted hp mm). pred_meas_fn(t, cmd5) -> predicted measured joints (rad, (n,5)) for the segment."""
    out = []
    for name, a, b in plan_slices(run):
        t, c, m = run["t"][a:b], run["cmd"][a:b, :5], run["meas"][a:b, :5]
        base = c[0] - m[0]
        ref = c - base
        hm = hp_mm(points_of, ref, m - ref, t, T, every)
        pm = pred_meas_fn(t, c)
        base_p = c[0] - pm[0]
        ref_p = c - base_p
        hpred = hp_mm(points_of, ref_p, pm - ref_p, t, T, every)
        out.append((name, np.arange(a, b), hm, hpred))
    return out


def near_mask(run, points_of=None, pre=1.5, post=1.5):
    """The heuristic near-piece rows of the old logs (no planned clearance logged): the jaw moved within +-1.5 s, or the measured TCP is under 55 mm."""
    t, c = run["t"], run["cmd"]
    near = np.zeros(len(t), bool)
    jaw = c[:, 5]
    for i in range(1, len(t)):
        j0 = int(np.searchsorted(t, t[i] - 0.5))
        if abs(jaw[i] - jaw[j0]) > 0.02:
            near |= (t >= t[i] - pre) & (t <= t[i] + post)
    near |= run["tcp_m"][:, 2] < 0.055
    return near


def metrics(hm, hp, near):
    """Fit quality on one set of rows: amplitude ratio (predicted / measured, max and p95), correlation, rms difference (mm); overall and near pieces."""
    ok = np.isfinite(hm) & np.isfinite(hp)
    def one(sel):
        sel = sel & ok
        if sel.sum() < 5:
            return None
        a, b = hm[sel], hp[sel]
        return dict(n=int(sel.sum()), max_meas=float(a.max()), max_pred=float(b.max()), amp_max=float(b.max() / max(a.max(), 1e-9)), amp_p95=float(np.percentile(b, 95) / max(np.percentile(a, 95), 1e-9)),
                    corr=float(np.corrcoef(a, b)[0, 1]) if a.std() > 1e-9 and b.std() > 1e-9 else float("nan"), rms=float(np.sqrt(np.mean((a - b) ** 2))))
    return dict(all=one(np.ones(len(hm), bool)), near=one(near))
