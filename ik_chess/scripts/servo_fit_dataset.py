"""Build the servo-fit dataset: per logged run, t, cmd, meas (rad) and the gravity torque (N m) of the twin at the commanded and the measured pose. python servo_fit_dataset.py RUNS_DIR OUT.npz"""
import json, os, sys
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ik_chess")); sys.path.insert(0, str(ROOT / "src")); sys.path.insert(0, str(Path(__file__).resolve().parent))
os.environ.setdefault("MUJOCO_GL", "osmesa")
from nov21_validate import build  # noqa: E402

cfg, bm, s, rng = build("clean", 1, str(ROOT / "calib" / "ik_real.json"))
tw = s.twin
out = {}
for d in sorted(Path(sys.argv[1]).glob("*/joints.jsonl")):
    recs = [json.loads(l) for l in open(d)]
    if len(recs) < 40 or "meas" not in recs[0]:
        continue
    c = np.array([r["cmd"] for r in recs], float); m = np.array([r["meas"] for r in recs], float)
    run = d.parent.name
    out[run + "/t"] = np.array([r["t"] for r in recs]); out[run + "/cmd"] = c; out[run + "/meas"] = m
    out[run + "/gc"] = np.array([tw.sag.gravity_torque(q[:5]) for q in c]); out[run + "/gm"] = np.array([tw.sag.gravity_torque(q[:5]) for q in m])
    out[run + "/tcp_m"] = np.array([tw.tcp_of(q[:5]) for q in m])
np.savez_compressed(sys.argv[2], **out)
print(len(out) // 6, "runs")
