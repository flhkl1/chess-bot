"""#189 follow-up: reversal feed-forward in the sim. For every near-piece move plan of the logged runs the logged command is taken as the PLAN; the feed-forward turns it into a command; the PLANT is the tracking model
with the stick zone / gravity gain scaled by a mismatch factor (the real arm is not the fitted model). Reports the predicted high-passed deviation in the near-piece phase and the predicted absolute deviation (mm) with and without it.
  python servo_fit_ff.py DS.npz RUNS_DIR FIT.json OUT.json"""
import json, os, sys
from dataclasses import replace
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "ik_chess")); sys.path.insert(0, str(ROOT / "src")); sys.path.insert(0, str(HERE))
os.environ.setdefault("MUJOCO_GL", "osmesa")
from nov21_validate import build  # noqa: E402
from servo_fit_lib import load_dataset, plan_slices, hp_mm, near_mask, STALL_RUN  # noqa: E402
from servo_fit_eval import tp  # noqa: E402
from real.servo_model import tracking_lag_series, reversal_feedforward, FIT189  # noqa: E402
DS, RUNS, FIT, OUT = sys.argv[1:5]
cfg, bm, s, rng = build("clean", 1, str(ROOT / "calib" / "ik_real.json")); tw = s.twin
R = load_dataset(DS, RUNS); R.pop(STALL_RUN, None)
P0 = FIT189
CASES = [("no feed-forward", None, 1.0), ("ff gain 1.0, plant = model", 1.0, 1.0), ("ff gain 1.0, plant stick zone x0.5", 1.0, 0.5), ("ff gain 1.0, plant stick zone x1.5", 1.0, 1.5),
         ("ff gain 0.5, plant = model", 0.5, 1.0), ("ff gain 0.5, plant stick zone x0.5", 0.5, 0.5), ("ff gain 0.5, plant stick zone x1.5", 0.5, 1.5)]
acc = {c[0]: [] for c in CASES}
for r, run in R.items():
    nm = near_mask(run)
    if not nm.any():
        continue
    per = {c[0]: [] for c in CASES}
    for name, a, b in plan_slices(run):
        sel = nm[a:b]
        if sel.sum() < 5:
            continue
        t, q, gt = run["t"][a:b], run["cmd"][a:b, :5], run["gc"][a:b]
        for label, gain, scale in CASES:
            plant = replace(P0, play0_rad=tuple(np.array(P0.play0_rad) * scale), play_per_nm=tuple(np.array(P0.play_per_nm) * scale))
            c = q if gain is None else reversal_feedforward(t, q, gt, P0, gain)
            pm = c - tracking_lag_series(t, c, gt, plant)               # gravity torque taken at the plan pose (the 1-2 deg of command shift changes it by under 1 %)
            refp = q - (q[0] - pm[0]); hp = hp_mm(tw.points_of, refp, pm - refp, t, every=2)          # guard quantity, reference = plan minus the standing offset
            dev = np.array([1000 * np.linalg.norm(tw.points_of(pm[i]) - tw.points_of(q[i]), axis=1).max() if i % 2 == 0 else np.nan for i in range(len(t))])     # absolute deviation of the arm from the plan (droop included)
            ok = sel & np.isfinite(hp)
            per[label].append((float(np.nanmax(np.where(ok, hp, np.nan))), float(np.nanmax(np.where(ok, dev, np.nan)))))
    for label in per:
        if per[label]:
            acc[label].append((np.max([x[0] for x in per[label]]), np.max([x[1] for x in per[label]])))
    print(r, flush=True)
out = {}
for label, v in acc.items():
    v = np.array(v)
    out[label] = dict(runs=len(v), near_hp_max_median=float(np.median(v[:, 0])), near_hp_max_worst=float(v[:, 0].max()), near_abs_dev_max_median=float(np.median(v[:, 1])), near_abs_dev_max_worst=float(v[:, 1].max()))
    print(label, json.dumps(out[label]))
json.dump(out, open(OUT, "w"), indent=1)
