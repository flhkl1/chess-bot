"""Dynamic servo behaviour from the team's relocate runs (15:47 and 16:01 Qd5-a2): is the lag asymmetric between moving down (with gravity) and up? usage: nov21_servo_dyn_fit.py RUN [RUN ...] (runs/<dir>/joints.jsonl)."""
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ik_chess"))
sys.path.insert(0, str(ROOT / "src"))
from real.boardlayout import load_model  # noqa: E402
from real.config import Config  # noqa: E402
from real.sag import SagModel  # noqa: E402
from real.session import DRY, Session  # noqa: E402

cfg = Config.load(str(ROOT / "calib" / "ik_real.json"))
cfg.setup = dict(cfg.setup)
cfg.setup["piece_profiles"] = str(ROOT / "calib" / "piece_profiles.json")
s = Session(cfg, load_model(str(ROOT / "calib" / "board_model.json")), DRY, out=lambda *a, **k: None)
tw = s.twin
sag = SagModel(tw)
J = ["pan", "lift", "elbow", "wflex", "roll"]
T, C, M = [], [], []
for run in sys.argv[1:]:
    rows = [json.loads(l) for l in open(ROOT / "runs" / run / "joints.jsonl")]
    t = np.array([r["t"] for r in rows]); c = np.array([r["cmd"] for r in rows]); m = np.array([r["meas"] for r in rows])
    T.append(t); C.append(c); M.append(m)
    ev = [json.loads(l) for l in open(ROOT / "runs" / run / "events.jsonl")]
    print(run, len(t), "rows,", "jaw cmd min/max deg", np.degrees(c[:, 5].min()).round(1), np.degrees(c[:, 5].max()).round(1))
t = np.concatenate(T); c = np.concatenate(C)[:, :5]; m = np.concatenate(M)[:, :5]
dt = np.median(np.diff(T[0]))
k = max(3, int(0.4 / dt)) | 1
def smooth(x):
    return np.apply_along_axis(lambda a: np.convolve(a, np.ones(k) / k, "same"), 0, x)
v = smooth(np.gradient(c, dt, axis=0))                       # commanded velocity rad/s
e = c - m                                                    # lag (rad)
tau = np.array([sag.gravity_torque(q) for q in m])
print("fit e_j = g*tau_j + a_up*v (v>0) / a_dn*v (v<0) ; units: g deg/Nm, a s")
for j in (1, 2, 3):
    mv = np.abs(v[:, j]) > np.radians(0.5)
    for nm, sel in (("up (v>0)", mv & (v[:, j] > 0)), ("down (v<0)", mv & (v[:, j] < 0))):
        if sel.sum() < 15:
            print(f"  {J[j]:6s} {nm}: too few samples ({sel.sum()})"); continue
        A = np.c_[tau[sel, j], v[sel, j]]
        co, *_ = np.linalg.lstsq(A, e[sel, j], rcond=None)
        r = e[sel, j] - A @ co
        print(f"  {J[j]:6s} {nm:11s} n={sel.sum():4d}  g={np.degrees(co[0]):6.2f} deg/Nm  a={co[1]:6.3f} s   rms {np.degrees(np.sqrt((r**2).mean())):.2f} deg   mean lag {np.degrees(e[sel, j].mean()):.2f} deg")
# TCP error: FK(meas) - FK(cmd) over the run; worst downward dip
tip_c = np.array([tw.tcp_of(q) for q in c[::3]]); tip_m = np.array([tw.tcp_of(q) for q in m[::3]])
dz = 1000 * (tip_m[:, 2] - tip_c[:, 2]); dxy = 1000 * np.linalg.norm(tip_m[:, :2] - tip_c[:, :2], axis=1)
print(f"TCP error measured-vs-commanded: z mean {dz.mean():.1f} min {dz.min():.1f} max {dz.max():.1f} mm; horizontal mean {dxy.mean():.1f} max {dxy.max():.1f} mm")
print("elbow lag extremes deg: min %.1f max %.1f" % (np.degrees(e[:, 2].min()), np.degrees(e[:, 2].max())))
