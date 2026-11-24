"""#189: held-out guard-metric evaluation. For every run: measured high-passed deviation (mm) against the prediction of (a) the old direction-dependent model (predicted_measured with DIR_GAIN / DIR_TAU) and
(b) the fitted tracking model, whose parameters come from the folds that did NOT see the run's group. Near-piece rows: the old logs' heuristic (`near_mask`) unless --clear is given (true clearance kinds).
  python servo_fit_eval.py DS.npz RUNS_DIR FIT.json [--params-key all|folds] [--out eval.json]"""
import argparse, json, os, sys
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "ik_chess")); sys.path.insert(0, str(ROOT / "src")); sys.path.insert(0, str(HERE))
os.environ.setdefault("MUJOCO_GL", "osmesa")
from nov21_validate import build  # noqa: E402
from servo_fit_lib import load_dataset, plan_slices, guard_series, near_mask, metrics, STALL_RUN  # noqa: E402
from real.servo_model import predicted_measured, tracking_lag_series, TrackingParams  # noqa: E402


def tp(d):
    return TrackingParams(**{k: (tuple(v) if isinstance(v, list) else v) for k, v in d.items()})


def run_eval(R, tw, params_for, near_fn=near_mask, every=2):
    rows = {}
    for r, run in R.items():
        nm = near_fn(run)
        res = {}
        for tag, fn in (("old", lambda t, c, run=run, a=None: None), ("new", None)):
            pass
        series = {}
        for tag in ("old", "new"):
            P = params_for(r) if tag == "new" else None
            def pm_fn(t, c, P=P, tag=tag, run=run):
                n = len(t)
                if tag == "old":
                    return predicted_measured(np.c_[c, np.zeros(n)], float(np.median(np.diff(t))), tw.sag.gravity_torque)[:, :5]
                gt = np.array([tw.sag.gravity_torque(q) for q in c])
                return c - tracking_lag_series(t, c, gt, P)
            series[tag] = guard_series(tw.points_of, run, pm_fn, every=every)
        hm = np.full(len(run["t"]), np.nan); h_old = hm.copy(); h_new = hm.copy()
        for (n1, idx, a1, b1), (n2, idx2, a2, b2) in zip(series["old"], series["new"]):
            hm[idx] = a1; h_old[idx] = b1; h_new[idx] = b2
        rows[r] = dict(old=metrics(hm, h_old, nm), new=metrics(hm, h_new, nm), hm=hm, h_old=h_old, h_new=h_new, near=nm)
    return rows


def summarize(rows):
    lines = []
    for scope in ("all", "near"):
        for tag in ("old", "new"):
            ms = [v[tag][scope] for v in rows.values() if v[tag][scope] is not None]
            if scope == "near":
                ms = [m for m in ms if m["max_meas"] > 5.0] if False else ms
            lines.append(dict(scope=scope, model=tag, runs=len(ms), amp_max_median=float(np.median([m["amp_max"] for m in ms])), amp_p95_median=float(np.median([m["amp_p95"] for m in ms])),
                              corr_median=float(np.nanmedian([m["corr"] for m in ms])), rms_median=float(np.median([m["rms"] for m in ms])), rms_mean=float(np.mean([m["rms"] for m in ms]))))
    return lines


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("ds"); ap.add_argument("runs"); ap.add_argument("fit"); ap.add_argument("--out", default=None)
    a = ap.parse_args()
    cfg, bm, s, rng = build("clean", 1, str(ROOT / "calib" / "ik_real.json")); tw = s.twin
    R = load_dataset(a.ds, a.runs); R.pop(STALL_RUN, None)
    F = json.load(open(a.fit))
    rows = run_eval(R, tw, lambda r: tp(F["folds"][F["groups"][r]]))
    print("%-18s %-16s | old: near max meas/pred amp corr rms | new: ..." % ("run", "group"))
    for r, v in rows.items():
        o, n = v["old"]["near"], v["new"]["near"]
        f = lambda m: "-" if m is None else "%5.1f/%5.1f %.2f %.2f %.2f" % (m["max_meas"], m["max_pred"], m["amp_max"], m["corr"], m["rms"])
        print("%-18s %-16s | %s | %s" % (r, F["groups"][r], f(o), f(n)))
    for l in summarize(rows):
        print(l)
    if a.out:
        json.dump({r: dict(old=v["old"], new=v["new"]) for r, v in rows.items()}, open(a.out, "w"), indent=1)
