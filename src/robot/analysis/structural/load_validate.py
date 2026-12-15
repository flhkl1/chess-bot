"""Validate the structural model's static joint-torque fractions (#453 endurance: elbow 34 % of stall at board poses) against the REAL long-arm loads of jack/long-arm-bringup
(release data-20261203, runs/*/joints.jsonl: Present_Load in % every 5 ticks, meas = measured joints in the planner frame, radians; Present_Load is the PWM duty in 0.1 %, treated like the team does
as a torque fraction).  For every logged row the model torque at the measured pose (qd = 0, PLA masses, camera, measured spring) is compared with the logged load.
  python load_validate.py DIR_WITH_RUNS -> results/structural/load_validate.json"""
import glob, json, sys
from pathlib import Path
import numpy as np
root = sys.argv[1]; sys.argv = ["x"]
import stability_whole as sw
from common import RESULTS, STALL_NM
arm = sw.Arm(0.06, ext=(140.0, 150.0))
names = ("pan", "shoulder_lift", "elbow_flex", "wrist_flex")
out = {}
allrows = []
for f in sorted(glob.glob(f"{root}/**/joints.jsonl", recursive=True)):
    run = Path(f).parent.name
    rows = [json.loads(l) for l in open(f)]
    rows = [r for r in rows if "load" in r]
    for r in rows:
        q = np.array(r["meas"][:4], float)
        tau = arm.eval(q)[2] / STALL_NM
        allrows.append((run, r.get("phase"), np.array(r["load"][:4], float) / 100.0, tau))
def stats(sel, label):
    L = np.array([a[2] for a in sel]); T = np.array([a[3] for a in sel])
    res = {}
    for j, n in enumerate(names[1:], 1):
        m, l = T[:, j], L[:, j]
        # signed: the model torque sign convention is the servo torque on the joint axis; the logged load carries the direction bit
        c = float(np.corrcoef(m, l)[0, 1]) if m.std() > 0 and l.std() > 0 else None
        ca = float(np.corrcoef(np.abs(m), np.abs(l))[0, 1]) if np.abs(m).std() > 0 and np.abs(l).std() > 0 else None
        slope = float(np.polyfit(np.abs(m), np.abs(l), 1)[0]) if np.abs(m).std() > 0 else None
        res[n] = dict(model_mean_abs=float(np.abs(m).mean()), real_mean_abs=float(np.abs(l).mean()), real_p95_abs=float(np.percentile(np.abs(l), 95)), model_p95_abs=float(np.percentile(np.abs(m), 95)),
                      corr_signed=c, corr_abs=ca, slope_abs_real_on_model=slope, ratio_of_means=float(np.abs(l).mean() / max(np.abs(m).mean(), 1e-9)), rows=int(len(sel)))
    return res
out["all_rows"] = stats(allrows, "all")
for ph in sorted({a[1] for a in allrows if a[1]}):
    sel = [a for a in allrows if a[1] == ph]
    if len(sel) >= 15:
        out[f"phase {ph}"] = stats(sel, ph)
# slow / quasi-static rows only: the hold poses (position change between neighbouring rows is not available here: use the phases that stop: approach, place, release, descent)
out["note"] = "model = static torque at the measured pose; real = Present_Load/100; ratio_of_means = mean|real| / mean|model|"
(RESULTS / "load_validate.json").write_text(json.dumps(out, indent=1))
print(json.dumps(out, indent=1))
