"""Rebuild the world at a trace frame and evaluate every go_home chain: python dbg_gohome.py TRACE.npz FRAME ROBOT [border] [piece_set]"""
import sys
from pathlib import Path
import numpy as np, mujoco
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for
from ik_chess.world import SimWorld
from ik_chess.motion import Skills, PREF_CLEAR
z = np.load(sys.argv[1], allow_pickle=True)
f, k = int(sys.argv[2]), int(sys.argv[3])
border = float(sys.argv[4]) if len(sys.argv) > 4 else 0.015
pset = sys.argv[5] if len(sys.argv) > 5 else "dgt_plastic_95"
L = layout_for(0.057, "long", two_robots=True, border=border, piece_set=pset)
w = SimWorld(L, seed=4, arm="long", offset_frac=0.25, knight_tidy=True)
q = z["q"][f]
w.d.qpos[:len(q)] = q
mujoco.mj_forward(w.m, w.d)
mos = [Skills(w, i) for i in range(2)]
mo = mos[k]
qa = w.meta["robots"][k]["qadr"]
mo.srv.q_cmd = np.array([w.d.qpos[a] for a in qa])
q0 = mo.q_now()
print("q0", np.round(q0, 2), "TCP", np.round(mo.kin.fk(q0[:5])[0], 3))
r = mo.ready_pose().copy(); r[5] = q0[5]; r[4] = q0[4]
goal = np.array(w.home_q[k], float).copy(); goal[5] = q0[5]; goal[4] = q0[4]
print("goal", np.round(goal, 2), "ready", np.round(r, 2))
chains = {"direct": [goal]}
for i, mids in enumerate(mo._mids(q0, goal)[1:]):
    chains[f"lifted{i}"] = mids + [goal]
for i, mids in enumerate(mo._mids(q0, r)):
    chains[f"viaready{i}"] = mids + [r, goal]
for i, mid in enumerate(mo._mids(goal, r)):
    chains[f"reversed{i}"] = [r] + list(reversed(mid)) + [goal]
for nm, chain in chains.items():
    pts, prev = [], q0
    for qq in chain:
        pts += mo._joint_path(prev, qq)
        prev = qq
    cl = mo.check(pts, mo.held, mo.rel)
    worst = (1.0, None)
    for qq in mo.densify(pts):
        d, who = mo.cl.min_dist(qq, None, None, detail=True)
        if d < worst[0]:
            worst = (d, who)
    zmin = min(mo.kin.fk(qq[:5])[0][2] for qq in pts)
    print(f"{nm:10s} check {cl*1000:7.1f} mm  true min {worst[0]*1000:7.1f} mm {worst[1][3] if worst[1] else ''}/{worst[1][2] if worst[1] else ''}  lowest TCP z {zmin:.3f}  npts {len(pts)}")
