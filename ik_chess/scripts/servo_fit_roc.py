"""#189 follow-up: model-relative guard ROC. Per plan of every logged run: measured and predicted high-passed deviation (mm, replay.py EMA, per tick); the guard trips when measured - predicted exceeds m for the
whole of a window of W seconds (W = 0 -> a single tick). The model is the fold fitted WITHOUT the run's group (the stall run uses the all-data fit).
  python servo_fit_roc.py DS.npz RUNS_DIR FIT.json OUT.npz"""
import json, os, sys
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "ik_chess")); sys.path.insert(0, str(ROOT / "src")); sys.path.insert(0, str(HERE))
os.environ.setdefault("MUJOCO_GL", "osmesa")
from nov21_validate import build  # noqa: E402
from servo_fit_lib import load_dataset, plan_slices, hp_mm  # noqa: E402
from servo_fit_eval import tp  # noqa: E402
from real.servo_model import tracking_lag_series  # noqa: E402
DS, RUNS, FIT, OUT = sys.argv[1:5]
cfg, bm, s, rng = build("clean", 1, str(ROOT / "calib" / "ik_real.json")); tw = s.twin
R = load_dataset(DS, RUNS); F = json.load(open(FIT))
A = {}
for r, run in R.items():
    P = tp(F["folds"][F["groups"][r]]) if r in F["groups"] else tp(F["all"])
    for name, a, b in plan_slices(run):
        t, c, m = run["t"][a:b], run["cmd"][a:b, :5], run["meas"][a:b, :5]
        ref = c - (c[0] - m[0]); hm = hp_mm(tw.points_of, ref, m - ref, t)
        pm = c - tracking_lag_series(t, c, run["gc"][a:b], P)
        refp = c - (c[0] - pm[0]); hp = hp_mm(tw.points_of, refp, pm - refp, t)
        k = f"{r}|{name}"
        A[k + "|t"], A[k + "|hm"], A[k + "|hp"] = t, hm, hp
        A[k + "|lag_deg"] = np.degrees(np.abs(c - m))
    print(r, flush=True)
np.savez_compressed(OUT, **A)
