"""Natural-fold study: which shapes (lift, elbow, wrist) x pan pass every hard constraint for
  single A      one robot (robot 0), overhead camera on its usual side (lens to the robot's right)
  single B      one robot, camera mirrored to the other side (rule: the camera side follows the fold side)
  double        two robots, camera A behind robot 0 and a second camera B (A rotated 180 deg about the board centre) behind robot 1; a point is
                'hidden' only when both cameras lose it; robot 1 uses the SAME joint angles as robot 0 (180-degree symmetric rig)
python scripts/restpose_cam2.py single_A|single_B|double SQUARE BORDER"""
import itertools, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from ik_chess import restpose as R
from ik_chess.arm import STALL
from ik_chess.imaging import BorderOcclusion, UnionOcclusion, place_camera_like
from ik_chess.motion import Skills
import find_imaging_pose as F

variant, sq, bd = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
two = variant == "double"
w = R.make_world("long", sq, bd, two_robots=two)
geo, sp = R.Geo(w), R.Spring("long")
n = len(w.meta["robots"])
if variant == "single_A":
    occ = BorderOcclusion(w, "overhead"); cams = "overhead"
elif variant == "single_B":
    place_camera_like(w, "view2", "overhead", "mirror_x"); occ = BorderOcclusion(w, "view2")
else:
    place_camera_like(w, "view2", "overhead", "rot180"); occ = UnionOcclusion(BorderOcclusion(w, "overhead"), BorderOcclusion(w, "view2"))
mos, ready = [], []
for k in range(n):
    try:
        m = Skills(w, k); r = m.ready_pose(); mos.append(m); ready.append(r)
    except Exception as e:
        mos.append(None); ready.append(np.array([0, -0.3, 0.9, 1.0, 0, 0.3])); print("no ready pose", k, e)


def planner_ok(k, q):
    m = mos[k]
    if m is None:
        return True
    r = ready[k].copy(); r[5], r[4] = q[5], q[4]
    if m.cl.min_dist(q) < 0.004:
        return False
    for mid in [[]] + m._mids(q, r)[1:]:
        pts, prev = [q], q
        for qq in (mid + [r]) if mid else [r]:
            pts += m._joint_path(prev, qq); prev = qq
        if m.check(pts) >= m.min_clear:
            return True
    return False


lifts = (-0.995, -0.77, -0.5, -0.25, 0.0, 0.25)
elbows = (1.0, 1.2, 1.4, 1.55)
wrists = (-1.45, -0.9, -0.3, 0.3, 0.9, 1.48)
pans = np.deg2rad(np.arange(-110, 111, 10.0))
res, why = [], {}
stand = [F.fold_standin(0), F.fold_standin(1)][:n]
for sh in itertools.product(lifts, elbows, wrists):
    for pan in pans:
        q = F.q6([pan, *sh])
        qs = [q.copy() for _ in range(n)]            # robot 1 (if any) = same joint angles (180-degree symmetric rig)
        R.set_poses(w, qs)
        bad = None
        for k in range(n):
            if R.self_collision(w, k, geo): bad = "self"
            elif geo.zmin(k) < R.FLOOR_MIN: bad = "floor"
            elif R.clearance(w, k, geo)[0] < R.CLEAR_MIN: bad = "clearance " + str(R.clearance(w, k, geo)[1])
            elif R.stand_clearance(w, geo, k) < R.CLEAR_MIN: bad = "stand"
            if bad: break
        if not bad and sp.tendon(q[1])[1] > F.SPRING_F_MAX: bad = "spring"
        if not bad:
            o = occ.measure()
            if o["hidden_points"] > 0: bad = "occluded"
            elif o["margin_px"] < F.MARGIN_PX and variant != "double": bad = "margin"
        if not bad and not all(planner_ok(k, q) for k in range(n)): bad = "planner"
        why[bad or "PASS"] = why.get(bad or "PASS", 0) + 1
        if not bad:
            tau = np.abs(R.hold_torque(w, 0, sp)) / STALL
            res.append((F.W_H * R.height(geo, 0) + F.W_SUM * tau.sum() + F.W_MAX * tau.max() + F.W_TRIP * R.trip_time(q, ready[0]), np.round(q[:4], 3).tolist(), round(R.height(geo, 0), 3), round(float(tau.sum()), 2), round(float(tau.max()), 2), round(float(R.trip_time(q, ready[0])), 2)))
print(variant, "reasons:", why, flush=True)
res.sort(key=lambda r: r[0])
for r in res[:15]:
    print("  cost %.2f q %s height %s tau_sum %s tau_max %s trip %s" % r, flush=True)
