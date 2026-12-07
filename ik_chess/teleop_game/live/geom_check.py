"""Dry check (never commands a servo) at the heights where picks happen: for every mission square, at the piece's grasp height and at the
controller's floor, which tilts the controller accepts (with no standing correction and with a live-like one), and the lowest point of the
gripper / jaws / wrist housing / camera against the board top at each accepted pose."""
import argparse, math, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import robot_teleop as rt                      # noqa: E402
import mujoco                                  # noqa: E402

fd, lp = rt.take_arm_lock()
assert fd is not None, f"the arm is in use ({lp})"
t = rt.Teleop(argparse.Namespace(config="calib/ik_real_long.json", dry=True, no_cameras=True))
t.build()
t._adopt_measured()
cl = t.twin.mo.cl
pm, rb = cl.pm, cl.rb
pd = mujoco.MjData(pm)
pd.qpos[:] = t.twin.w.d.qpos
print("rb keys", sorted(rb.keys()) if hasattr(rb, "keys") else rb)
gh = {k: float(r["height_m"]) for k, r in (t.twin.grasp_report or {}).items()}
print("grasp heights mm", {k: round(1000 * v, 1) for k, v in gh.items()}, "floor (tool point) mm above top", round(1000 * (t.floor - t.top), 1), "tip_below mm", round(1000 * t.tip_below, 1))

def lowest(q5):
    for a, v in zip(rb["qadr"][:5], q5):
        pd.qpos[a] = v
    mujoco.mj_kinematics(pm, pd)
    best = (1e9, "")
    for gi in cl.distal_g:
        R, c = pd.geom_xmat[gi].reshape(3, 3), pd.geom_xpos[gi]
        if pm.geom_type[gi] == mujoco.mjtGeom.mjGEOM_MESH:
            mid = pm.geom_dataid[gi]
            V = pm.mesh_vert[pm.mesh_vertadr[mid]: pm.mesh_vertadr[mid] + pm.mesh_vertnum[mid]]
        else:
            a = pm.geom_aabb[gi]
            V = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * a[3:] + a[:3]
        z = float((c + V @ R.T)[:, 2].min())
        if z < best[0]:
            best = (z, mujoco.mj_id2name(pm, mujoco.mjtObj.mjOBJ_GEOM, gi) or f"geom{gi}")
    return best

MISSIONS = ["e2e4", "e7e5", "g1f3", "b8c6", "f1c4", "f8c5", "c2c3", "g8f6", "d2d3", "d7d6"]
KIND = {"e2": "pawn", "e7": "pawn", "g1": "knight", "b8": "knight", "f1": "bishop", "f8": "bishop", "c2": "pawn", "g8": "knight", "d2": "pawn", "d7": "pawn"}
corr_live = np.radians([0.48, 2.05, -2.08, 0.2, 0.23])
worst_low = (1e9, None)
t._low_goal = 1e9                              # strict: the hand above the board top (no 'no lower than now' allowance)
import time as _time
_t0 = _time.perf_counter(); _n = 0
for _ in range(200):
    t._pose_ok(t.q_goal, t.g_cmd); _n += 1
print(f"_pose_ok: {(_time.perf_counter() - _t0) / _n * 1000:.2f} ms per call")
for u in MISSIONS:
    kind = KIND[u[:2]]
    for sq in (u[:2], u[2:]):
        c = t.sq[sq][0].copy()
        line = [f"{u} {sq} ({kind}, r {1000 * np.linalg.norm(c[:2] - np.asarray(t.kin.pan_xy)):.0f} mm):"]
        for zname, z in (("grasp", t.top + gh.get(kind, 0.02)), ("floor", t.floor)):
            p = c.copy(); p[2] = z
            yaw = t._radial_yaw(p)
            ok0, okL, lows = [], [], []
            prev = None
            for tilt in range(-50, 51, 5):
                r = t.kin.solve(p, yaw, tilt, prev, iters=60) if prev is not None else None
                if r is None or r[1] > rt.POS_TOL or r[2] > rt.TILT_TOL or abs(r[3]) > rt.YAW_TOL:
                    r = t._solve_multi(p, yaw, tilt, extra=[t.q_goal[:5]])
                q, perr, terr, yerr = r
                if perr > rt.POS_TOL or terr > rt.TILT_TOL or abs(yerr) > rt.YAW_TOL:
                    continue
                prev = q
                t.corr = np.zeros(5)
                if t._pose_ok(q, t.g_cmd):
                    ok0.append(tilt)
                    zl, nm = lowest(q)
                    lows.append((round(1000 * (zl - t.top), 1), tilt, nm))
                    if zl < worst_low[0]:
                        worst_low = (zl, f"{sq} {zname} tilt {tilt}: {nm} {1000 * (zl - t.top):.1f} mm")
                t.corr = corr_live
                if t._pose_ok(q, t.g_cmd):
                    okL.append(tilt)
            t.corr = np.zeros(5)
            rng = lambda L: f"{L[0]}..{L[-1]} ({len(L)})" if L else "NONE"
            lo = min(lows) if lows else None
            line.append(f"{zname}: tilts {rng(ok0)} | with live corr {rng(okL)} | lowest point {lo}")
        print("  ".join(line))
print("lowest distal point anywhere:", worst_low[1])
