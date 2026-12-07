"""Dry diagnostic (never commands a servo): where the board's squares are, why a straight push stops, and which tilts reach each square."""
import argparse, math, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import robot_teleop as rt                     # noqa: E402
from real.safety import floor_at               # noqa: E402

fd, lp = rt.take_arm_lock()
assert fd is not None, f"the arm is in use ({lp})"
t = rt.Teleop(argparse.Namespace(config="calib/ik_real_long.json", dry=True, no_cameras=True))
t.build()
t._adopt_measured()
P = lambda v: [round(float(x) * 1000, 1) for x in v]
L = t.lim
print("lim lo", np.degrees(L.lo).round(1).tolist(), "hi", np.degrees(L.hi).round(1).tolist())
print("ws_xy", L.ws_xy, "ws_z", L.ws_z, "z_floor", L.z_floor)
print("tcp", P(t.target_p), "tilt", round(t.target_tilt, 1), "yaw deg", round(math.degrees(t.target_yaw), 1), "q", np.degrees(t.q_goal).round(1).tolist())
print("box", P(t.box[0]), P(t.box[1]), "top", round(t.top * 1000, 1), "floor", round(t.floor * 1000, 1), "pan_xy", P(t.kin.pan_xy))
for s in ["a1", "h1", "a8", "h8", "e2", "e4", "e5", "e7", "d4"]:
    c = t.sq[s][0]
    print(f"  {s} {P(c)} radius {np.linalg.norm(c[:2] - np.asarray(t.kin.pan_xy)) * 1000:.0f} mm")

def why(q, p):
    q6 = t._send_of(q, t.g_cmd)
    r = []
    if (q6[:6] < L.lo - 1e-9).any() or (q6[:6] > L.hi + 1e-9).any():
        bad = [i for i in range(6) if q6[i] < L.lo[i] - 1e-9 or q6[i] > L.hi[i] + 1e-9]
        r.append("joint limit " + ",".join(f"j{i}={math.degrees(q6[i]):.1f}" for i in bad))
    pr = np.asarray(t.twin.tcp_of(q6[:5]), float)
    if not (L.ws_xy[0] <= pr[0] <= L.ws_xy[1] and L.ws_xy[2] <= pr[1] <= L.ws_xy[3] and L.ws_z[0] <= pr[2] <= L.ws_z[1]):
        r.append(f"workspace {P(pr)}")
    if L.z_floor is not None and pr[2] < floor_at(L, pr) - 1e-4:
        r.append("hover floor")
    if float(t.kin.fk(q)[0][2]) < t.floor - 1e-4:
        r.append("gripper floor")
    return r or ["pose ok"]

def push(d, n=90):
    start = t.target_p.copy(); fails = 0; first = None
    for i in range(n):
        p = t.target_p + np.array([d[0], d[1], d[2]]) * 0.040 / 30
        q, perr, terr, yerr = t.kin.solve(p, t.target_yaw, t.target_tilt, t.q_goal[:5], iters=10)
        if not t._accept(p, t.target_yaw, t.target_tilt):
            fails += 1
            if first is None:
                first = f"tick {i} at {P(p)}: pos err {perr * 1000:.1f} mm, tilt err {terr:.1f}, yaw err {yerr:.3f}, {why(q, p)}, q {np.degrees(q).round(1).tolist()}"
    print(f"push {d} for {n} ticks: moved {np.linalg.norm(t.target_p - start) * 1000:.0f} mm of {n * 40 / 30:.0f}, {fails} refused; first refusal: {first}")

push((0, 1, 0))
t._adopt_measured()
push((0, -1, 0))
t._adopt_measured()

for s in ["e2", "e4", "e5", "e7", "a1", "h1", "a8", "h8"]:
    c = t.sq[s][0].copy(); c[2] = t.top + 0.05
    feas = {}
    for tilt in range(-60, 61, 5):
        for nm, yaw in (("keep", t.target_yaw), ("radial", t._radial_yaw(c))):
            q, perr, terr, yerr = t._solve_multi(c, yaw, tilt, extra=[t.q_goal[:5]])
            ok = perr <= rt.POS_TOL and terr <= rt.TILT_TOL and abs(yerr) <= rt.YAW_TOL and t._pose_ok(q, t.g_cmd)
            if ok:
                feas.setdefault(nm, []).append(tilt)
            elif tilt in (-30, 0, 30) and nm == "radial":
                feas.setdefault("why", []).append(f"{tilt}: perr {perr*1000:.0f} terr {terr:.0f} {why(q, c)}")
    print(f"{s} 5 cm above the board: feasible tilts {feas}")
