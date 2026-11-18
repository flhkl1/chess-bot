"""Search an imaging (parking) pose per robot that keeps the arm out of the overhead camera's view of the board.
python scripts/find_imaging_pose.py ARM SQUARE BORDER  -> prints the best joint vectors and the occlusion percentages."""
import itertools, json, sys
from pathlib import Path
import chess, mujoco, numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.arm import HOME_Q
from ik_chess.geometry import layout_for
from ik_chess.imaging import Occlusion
from ik_chess.motion import Skills
from ik_chess.world import SimWorld

arm, sq, bd = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
L = layout_for(sq, arm, border=bd, two_robots=True)
w = SimWorld(L, seed=3, arm=arm)
w.setup(chess.Board())
occ = Occlusion(w)
m, d = w.m, w.d
rbs = w.meta["robots"]


def arm_geoms(k):
    ids = set()
    for b in range(m.nbody):
        x = b
        while x > 0:
            if x == rbs[k]["base"]:
                ids.add(b)
                break
            x = m.body_parentid[x]
    return np.isin(m.geom_bodyid, list(ids))


def contacts_bad(k, ag):
    for i in range(d.ncon):
        c = d.contact[i]
        if (ag[c.geom1] or ag[c.geom2]) and c.dist < 0.002:
            return True
    return False


for s in w.servos:
    s.set_pose(HOME_Q)
best_q = {}
readies = [Skills(w, k).ready_pose() for k in (0, 1)]    # prefer parking poses CLOSE to the working area (short trips)
grid = list(itertools.product((-1.9, -1.6, -1.3, -1.0, -0.7, 0.0, 0.7, 1.0, 1.3, 1.6, 1.9), (-1.74, -1.4, -0.9, -0.5, 0.0, 0.5), (-1.5, -0.5, 0.3, 1.0, 1.69), (-1.5, -0.5, 0.5, 1.5)))
for k in (0, 1):
    ag = arm_geoms(k)
    res = []
    for pan, lift, el, wf in grid:
        q = np.array([pan, lift, el, wf, 0.0, 0.3])
        if lift < m.jnt_range[m.joint(rbs[k]['prefix'] + 'shoulder_lift').id][0] - 1e-6:
            continue                      # outside the arm's joint range (long arm: lift >= -57 deg)
        w.servos[k].set_pose(q)
        mujoco.mj_forward(m, d)
        if contacts_bad(k, ag):
            continue
        p, f = occ.measure()
        res.append((f * 1000 + p + 0.01 * float(np.abs(q[:4] - readies[k][:4]).max()), p, f, q))      # occlusion first, then the shortest trip
    res.sort(key=lambda r: r[0])
    print(f"robot {k}: {len(res)} collision-free poses; best 3:", [(round(r[1], 1), round(r[2], 1), np.round(r[3][:4], 2).tolist()) for r in res[:3]], flush=True)
    w.servos[k].set_pose(res[0][3] if res else HOME_Q)
    best_q[k] = (res[0][3].tolist() if res else HOME_Q.tolist(), res[0][1] if res else None, res[0][2] if res else None)
p, f = occ.measure()
print("both parked: partly occluded %.1f %%, fully %.1f %%" % (p, f))
print(json.dumps(dict(arm=arm, square=sq, border=bd, poses=best_q, partly=p, fully=f)))
