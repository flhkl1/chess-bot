"""Capture the exact waypoint list Skills.go_home flushes (lift-off column queued first, as _press does) at a trace state, with whatever ik_chess this file sits in
(HEAD or the pinned copy), and evaluate the OLD smoother (traj._spline) on it.   python capture_gohome.py TRACE.npz FRAME ROBOT OUT.npy [border] [set]"""
import sys
from pathlib import Path
import numpy as np, mujoco
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for
from ik_chess.world import SimWorld
from ik_chess.motion import Skills, YAWS
from ik_chess.traj import _spline
z = np.load(sys.argv[1], allow_pickle=True)
f0, k, out_f = int(sys.argv[2]), int(sys.argv[3]), sys.argv[4]
border = float(sys.argv[5]) if len(sys.argv) > 5 else 0.015
pset = sys.argv[6] if len(sys.argv) > 6 else "dgt_plastic_95"
L = layout_for(0.057, "long", two_robots=True, border=border, piece_set=pset)
w = SimWorld(L, seed=4, arm="long", offset_frac=0.25, knight_tidy=True)
q = z["q"][f0]
w.d.qpos[:len(q)] = q
mujoco.mj_forward(w.m, w.d)
mos = [Skills(w, i) for i in range(2)]
mo = mos[k]
qa = w.meta["robots"][k]["qadr"]
mo.srv.q_cmd = np.array([w.d.qpos[a] for a in qa])
q_press = mo.q_now()
xy = L.button_xy(k != 0)
zt = L.button_top
z_lo = zt - L.button_travel + 0.0063 - 0.007
z_hi = zt + 0.045
qs = None
for tilt in mo.tilts:
    for yaw in mo.yaw_order(YAWS[::3], xy):
        qs = mo.column(np.asarray(xy), z_hi, z_lo, yaw, tilt, q_press[:5])
        if qs is not None:
            break
    if qs is not None:
        break
mo._pq = [np.asarray(x, float) for x in mo.with_g(qs[::-1], -0.17)]
cap = {}
def fake_flush():
    cap["pts"] = [np.asarray(x, float).copy() for x in mo._pq]
    mo._pq, mo._pc = [], []
mo.flush = fake_flush
mo.go_home()
P = np.vstack([mo.srv.q_cmd[None], np.array(cap["pts"])])
keep = [0] + [i for i in range(1, len(P)) if np.abs(P[i] - P[i - 1]).max() > 1e-7]
P = P[keep]
dq = np.abs(np.diff(P, axis=0))
S = np.concatenate([[0], np.cumsum(dq[:, :5].max(1) + 0.3 * dq[:, 5])])
sp = _spline(S, P)
sdn = np.linspace(0, S[-1], 600)
lin = np.stack([np.interp(sdn, S, P[:, j]) for j in range(6)], -1)
o = sp(sdn)
print("waypoints", len(P), "S", round(float(S[-1]), 3), "waypoint pan range", np.round([P[:, 0].min(), P[:, 0].max()], 2).tolist())
print("OLD smoother max deviation per joint", np.round(np.abs(o - lin).max(0), 3).tolist(), "pan of the smoothed path", np.round([o[:, 0].min(), o[:, 0].max()], 2).tolist())
np.save(out_f, P)
print("saved", out_f)
