# 2026-12-07 (#542): moved from the session scratchpad; run from the rig checkout (chess-bot-long-arm) with ik_py.sh.
"""Run from the rig checkout. The encoder-INVISIBLE droop as gravity torque x compliance: FK_z(measured q) - real_z = sum_j Jz_j(q) tau_j(q) g_j."""
import json, sys
import numpy as np
sys.path.insert(0, "ik_chess")
from real import paths  # noqa
from real.config import Config
from real.twin import Twin
from real.boardlayout import load_model
cfg = Config.load("calib/ik_real_long.json")
tw = Twin(cfg, load_model(cfg.board_model))
kin, L, sag = tw.kin, tw.L, tw.sag
ARM = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
old_r = json.load(open("calib/joint_residual_long.json.pre_flattop_20261207")); new_r = json.load(open(cfg.joint_residual))
dres = np.radians([float(new_r.get(m, 0)) - float(old_r.get(m, 0)) for m in ARM])
rows = []
for h in json.load(open(sys.argv[1])):
    if h["gap_mm"] is None:
        continue
    q = np.asarray(h["q"], float)[:5] + dres
    rows.append((h["name"], q, float(h["gap_mm"]), bool(h.get("touching"))))
for name, run, gap in (("e5 flat_top", "20261207_143806", 20), ("a8 flat_top", "20261207_143929", 16), ("h8 flat_top", "20261207_144038", 10),
                       ("a1 flat_top", "20261207_144155", 4), ("h1 flat_top", "20261207_144309", 13),
                       ("d3 r2", "20261207_151739", 23), ("c2 r2", "20261207_152051", 15), ("f2 r2", "20261207_152240", 26),
                       ("b1 r2", "20261207_152423", 3), ("d1 r2", "20261207_152544", 15)):
    J = [json.loads(l) for l in open(f"runs/{run}/joints.jsonl")]
    q = np.median(np.array([r["meas"] for r in J[-30:]]), 0)[:5]
    rows.append((name, q, float(gap), False))
X, d, names, reach = [], [], [], []
for name, q, gap, touch in rows:
    p, R = kin.fk(q)
    tip = np.asarray(p) + (-R[:, 2]) * 0.0063
    zfk = (tip[2] - L.top_at(tip[:2])) * 1000
    tau = sag.gravity_torque(q)
    Jz = sag._jac(q)[2]
    X.append([Jz[j] * tau[j] * 1000 for j in (1, 2, 3)])      # mm per (rad/Nm) of compliance
    d.append(zfk - gap); names.append(name); reach.append(float(np.linalg.norm(tip[:2] - kin.pan_xy)))
X, d, reach = np.array(X), np.array(d), np.array(reach)
def fit(A, y):
    return np.linalg.lstsq(A, y, rcond=None)[0]
models = {
    "torque (lift, elbow, wrist) + c0": np.c_[X, np.ones(len(d))],
    "torque (lift, elbow, wrist)": X,
    "torque (lift+elbow+wrist one gain) + c0": np.c_[X.sum(1), np.ones(len(d))],
    "reach^2 + c0 (the home_floor form)": np.c_[(reach / 0.436) ** 2, np.ones(len(d))],
}
for k, A in models.items():
    c = fit(A, d); res = d - A @ c
    loo = [d[i] - A[i] @ fit(np.delete(A, i, 0), np.delete(d, i)) for i in range(len(d))]
    print(f"{k:42s} coef {np.round(c, 4).tolist()}  rms {np.sqrt(np.mean(res**2)):.1f}  LOO rms {np.sqrt(np.mean(np.square(loo))):.1f}  LOO max {np.max(np.abs(loo)):.1f} mm")
A = models["torque (lift, elbow, wrist) + c0"]; c = fit(A, d)
loo = [d[i] - A[i] @ fit(np.delete(A, i, 0), np.delete(d, i)) for i in range(len(d))]
print("\nper hold (torque + c0):")
for n, r, di, pi, li in zip(names, reach, d, A @ c, loo):
    print(f"  {n:36s} reach {r*1000:4.0f}  FK-real {di:+6.1f}  model {pi:+6.1f}  LOO err {li:+5.1f}")
print("existing (encoder) gains", cfg.sag_gain_rad_per_nm)
from scipy.optimize import lsq_linear
print("\nnon-negative compliances (lift, elbow, wrist >= 0), c0 free:")
for k, A, lb in (("3 gains + c0", np.c_[X, np.ones(len(d))], [0, 0, 0, -np.inf]), ("1 gain + c0", np.c_[X.sum(1), np.ones(len(d))], [0, -np.inf]),
                 ("lift gain only + c0", np.c_[X[:, 0], np.ones(len(d))], [0, -np.inf])):
    ub = [np.inf] * len(lb)
    c = lsq_linear(A, d, bounds=(lb, ub)).x
    loo = [d[i] - A[i] @ lsq_linear(np.delete(A, i, 0), np.delete(d, i), bounds=(lb, ub)).x for i in range(len(d))]
    r1 = [i for i, n in enumerate(names) if n.startswith(("a1", "h1"))]
    print(f"  {k:22s} coef {np.round(c, 4).tolist()}  rms {np.sqrt(np.mean((d - A @ c)**2)):.1f}  LOO rms {np.sqrt(np.mean(np.square(loo))):.1f}  rank-1 LOO {np.round(np.array(loo)[r1], 1).tolist()}")
print("\nlift compliance only, NO offset (zero droop at zero torque):")
A = X[:, :1]
c = lsq_linear(A, d, bounds=([0], [np.inf])).x
loo = [d[i] - A[i] @ lsq_linear(np.delete(A, i, 0), np.delete(d, i), bounds=([0], [np.inf])).x for i in range(len(d))]
print(f"  g_lift {c[0]:.4f} rad/Nm  rms {np.sqrt(np.mean((d - A @ c)**2)):.1f}  LOO rms {np.sqrt(np.mean(np.square(loo))):.1f}")
for n, di, pi in zip(names, d, A @ c):
    if any(s in n for s in ("flat_top", "r2")):
        print(f"    {n:22s} FK-real {di:+5.1f}  model {pi:+5.1f}")
