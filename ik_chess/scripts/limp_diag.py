"""Which parts touch what when the servos lose power at a parked pose?  python limp_diag.py SQUARE_M BORDER_M q_lift q_elbow q_wrist [pan]   (both robots parked at the same pose)
Prints, per contact class, the first time/geom pair, the final pose and the TCP, so a failing limp test of find_center_home.py can be explained (issue #113)."""
import sys
from pathlib import Path
import mujoco
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import restpose as R

sq, bd = float(sys.argv[1]), float(sys.argv[2])
lift, el, wr = (float(x) for x in sys.argv[3:6])
pan = float(sys.argv[6]) if len(sys.argv) > 6 else 0.0
w = R.make_world("long", sq, bd)
geo, spring = R.Geo(w), R.Spring("long")
q = np.array([pan, lift, el, wr, 0.0, 0.3])
R.set_poses(w, [q, q])
m = w.m
m2 = mujoco.MjModel.from_binary_path(R._dump(m))
m2.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_ACTUATION)
rbs = w.meta["robots"]
for r in rbs:
    m2.jnt_range[m2.joint(r["prefix"] + "shoulder_lift").id, 0] = R.LIFT_HARD
m2.dof_frictionloss[:] = m.dof_frictionloss
d2 = mujoco.MjData(m2)
d2.qpos[:] = w.d.qpos
mujoco.mj_forward(m2, d2)
first = {}
traj = []
for s in range(int(5.0 / m2.opt.timestep)):
    mujoco.mj_step(m2, d2)
    if s % 5 == 0:
        for i in range(d2.ncon):
            c = d2.contact[i]
            a1, a2 = geo.cls[c.geom1], geo.cls[c.geom2]
            for k in (0, 1):
                for me, ot, gm, go in ((a1, a2, c.geom1, c.geom2), (a2, a1, c.geom2, c.geom1)):
                    if me == f"robot{k}" and ot in ("board", "piece", "clock", "tray", "other", f"robot{1-k}"):
                        key = (k, ot, m2.body(m2.geom_bodyid[gm]).name, m2.body(m2.geom_bodyid[go]).name)
                        if key not in first:
                            first[key] = (round(d2.time, 2), round(float(c.dist) * 1000, 2))
    if s % 500 == 0:
        traj.append((round(d2.time, 2), [np.round([d2.qpos[a] for a in r["qadr"][:4]], 2).tolist() for r in rbs]))
print("start", np.round(q[:4], 3).tolist())
for t in traj:
    print("t", t)
for k_, v in sorted(first.items(), key=lambda kv: kv[1]):
    print("first contact", k_, "t=%.2f s, dist %.2f mm" % v)
