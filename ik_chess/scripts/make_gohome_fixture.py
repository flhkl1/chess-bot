"""Rebuild the exact waypoint list of the g004 ply-3 'press' flush (lift-off column + go-home chain, as Skills._go queues it) at the trace state and
check the OLD smoother on it. Saves tests/fixtures/g004_gohome_waypoints.npy.   python make_gohome_fixture.py TRACE.npz FRAME ROBOT"""
import sys
from pathlib import Path
import numpy as np, mujoco
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for
from ik_chess.world import SimWorld
from ik_chess.motion import Skills, YAWS
from ik_chess.traj import _spline
z = np.load(sys.argv[1], allow_pickle=True)
f0, k = int(sys.argv[2]), int(sys.argv[3])
L = layout_for(0.057, "long", two_robots=True, border=0.015, piece_set="dgt_plastic_95")
w = SimWorld(L, seed=4, arm="long", offset_frac=0.25, knight_tidy=True)
q = z["q"][f0]
w.d.qpos[:len(q)] = q
mujoco.mj_forward(w.m, w.d)
mos = [Skills(w, i) for i in range(2)]
mo = mos[k]
qa = w.meta["robots"][k]["qadr"]
mo.srv.q_cmd = np.array([w.d.qpos[a] for a in qa])
q_press = mo.q_now()
# the lift-off column exactly as _press builds it
xy = L.button_xy(k != 0)
zt = L.button_top
z_lo = zt - L.button_travel + 0.0063 - 0.007
z_hi = zt + 0.045
best = None
for tilt in mo.tilts:
    for yaw in mo.yaw_order(YAWS[::3], xy):
        qs = mo.column(np.asarray(xy), z_hi, z_lo, yaw, tilt, q_press[:5])
        if qs is not None:
            best = qs
            break
    if best is not None:
        break
lift = mo.with_g(best[::-1], -0.17)
mo._pq = [np.asarray(x, float) for x in lift]
q0 = mo.q_now()
r = mo.ready_pose().copy(); r[5] = q0[5]; r[4] = q0[4]
goal = np.array(w.home_q[k], float).copy(); goal[5] = q0[5]; goal[4] = q0[4]
fold = np.array([q0[0], goal[1], goal[2], goal[3], q0[4], q0[5]])
chains = [[fold, goal], [goal]] + [m + [goal] for m in mo._mids(q0, goal)[1:]]
paths = []
for chain in chains:
    pts, prev = [], q0
    for qq in chain:
        pts += mo._joint_path(prev, qq); prev = qq
    paths.append((pts, mo.check(pts, mo.held, mo.rel)))
chosen = next(p for thr in (0.005, 0.002, 0.0005) for p, cl in paths if cl >= thr)
Q = np.vstack([np.asarray(mo._pq), np.asarray(chosen)])
P = np.vstack([mo.q_now()[None], Q]) if False else np.vstack([mo.srv.q_cmd[None], Q])
keep = [0] + [i for i in range(1, len(P)) if np.abs(P[i] - P[i - 1]).max() > 1e-7]
P = P[keep]
dq = np.abs(np.diff(P, axis=0))
S = np.concatenate([[0], np.cumsum(dq[:, :5].max(1) + 0.3 * dq[:, 5])])
sp = _spline(S, P)
sdn = np.linspace(0, S[-1], 400)
lin = np.stack([np.interp(sdn, S, P[:, j]) for j in range(6)], -1)
out = sp(sdn)
print("waypoints", len(P), "S range", round(float(S[-1]), 3), "pan range of the waypoints", round(float(P[:, 0].min()), 2), round(float(P[:, 0].max()), 2))
print("OLD smoother: max deviation from the waypoint polyline per joint", np.round(np.abs(out - lin).max(0), 3).tolist())
print("OLD smoother: pan of the smoothed path min/max", round(float(out[:, 0].min()), 2), round(float(out[:, 0].max()), 2))
out_f = Path(__file__).resolve().parents[1] / "tests" / "fixtures" / "g004_gohome_waypoints.npy"
np.save(out_f, P)
print("saved", out_f)
