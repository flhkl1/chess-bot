"""#147: the servo / guard PREDICTION model (real/servo_model.predicted_measured + the replayer's high-passed guard) against what the arm did, on every logged run that has both the command and the measured joints.
Per run: the MEASURED high-passed deviation (mm) of the TCP and distal geoms between the measured pose and (command - standing offset at the start), EMA 1 s, as the replayer's stall / near-piece guards compute it,
and the PREDICTED one (the command run through the model). Near-piece phases are the heuristic of nov21_replay_check.py (jaw moving +-1.5 s, or TCP < 55 mm) because the old logs carry no planned clearance.
python nov21_model_vs_measured.py RUNS_DIR [--out x.json]"""
import argparse, json, sys, os
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ik_chess")); sys.path.insert(0, str(ROOT / "src")); sys.path.insert(0, str(Path(__file__).resolve().parent))
os.environ.setdefault("MUJOCO_GL", "osmesa")
from nov21_validate import build  # noqa: E402
from real.servo_model import predicted_measured  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("dir")
ap.add_argument("--out", default=None)
a = ap.parse_args()
cfg, bm, s, rng = build("clean", 1, str(ROOT / "calib" / "ik_real.json"))
tw = s.twin
rows_out = []


def hp_series(ref, e, dt, T=1.0):
    k = dt / (T + dt)
    ema = e[0].copy()
    out = []
    for i in range(len(ref)):
        ema = ema + k * (e[i] - ema)
        out.append(1000.0 * np.linalg.norm(tw.points_of(ref[i] + (e[i] - ema)) - tw.points_of(ref[i]), axis=1).max() if i % 2 == 0 else np.nan)
    return np.array(out)[::2]


for d in sorted(Path(a.dir).glob("*/joints.jsonl")):
    recs = [json.loads(l) for l in open(d)]
    if len(recs) < 40 or "meas" not in recs[0]:
        continue
    t = np.array([r["t"] for r in recs]); c = np.array([r["cmd"] for r in recs], float); m = np.array([r["meas"] for r in recs], float)
    dt = float(np.median(np.diff(t)))
    base = c[0, :5] - m[0, :5]
    ref = c[:, :5] - base
    e_meas = m[:, :5] - ref
    hp_meas = hp_series(ref, e_meas, dt)
    pm = predicted_measured(c, dt, tw.sag.gravity_torque)
    base_p = c[0, :5] - pm[0, :5]
    ref_p = c[:, :5] - base_p
    hp_pred = hp_series(ref_p, pm[:, :5] - ref_p, dt)
    jaw = c[:, 5]
    act = np.zeros(len(t), bool); k5 = max(1, int(0.5 / dt)); act[k5:] = np.abs(jaw[k5:] - jaw[:-k5]) > 0.02
    near = np.zeros(len(t), bool)
    for i0 in np.flatnonzero(act):
        near[max(0, i0 - int(1.5 / dt)):i0 + int(1.5 / dt) + 1] = True
    near |= np.array([tw.tcp_of(q[:5])[2] < 0.055 for q in m])
    near = near[::2][:len(hp_meas)]
    n = min(len(hp_meas), len(hp_pred), len(near))
    hm, hpred, nr = hp_meas[:n], hp_pred[:n], near[:n]
    r = dict(run=d.parent.name, dt=round(dt, 4), rows=len(t), measured_max=round(float(hm.max()), 1), predicted_max=round(float(hpred.max()), 1),
             measured_near_max=round(float(hm[nr].max()), 1) if nr.any() else None, predicted_near_max=round(float(hpred[nr].max()), 1) if nr.any() else None,
             near_ticks=int(nr.sum()), rms_err_mm=round(float(np.sqrt(np.mean((hm - hpred) ** 2))), 2), corr=round(float(np.corrcoef(hm, hpred)[0, 1]), 2),
             predicted_trips_5mm_near=int((hpred[nr] > 5).sum()) if nr.any() else 0, measured_over_5mm_near=int((hm[nr] > 5).sum()) if nr.any() else 0)
    rows_out.append(r)
    print(json.dumps(r), flush=True)
if a.out:
    json.dump(rows_out, open(a.out, "w"), indent=1)
