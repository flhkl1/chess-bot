"""Kinematic calibration from Andrew's 80 fixed-jaw touches (ground truth: the lattice points; calib/main42/touch_pts.fixed.jsonl).
Unknowns: joint zero offsets of shoulder_lift, elbow_flex, wrist_flex (rad; the pan offset is the board's yaw), the swivel play b (pan reads
b behind the arm in the walking direction), optionally length scales of the upper arm and forearm. The board pose is solved in closed form
(Kabsch) inside every evaluation. Prints the residuals before/after."""
import sys, json, numpy as np
exec(open("calib/main42/jawtip.py").read().split("src = sys.argv")[0])
from scipy.optimize import least_squares
SQ = 42.0
rows = [json.loads(l) for l in open("calib/main42/touch_pts.fixed.jsonl")]
FR = np.array([[int(v) for v in r["label"][1:].split(",")] for r in rows])
Q = np.array([r["q"][:5] for r in rows])
B = np.c_[FR * SQ, np.zeros(len(FR))]
# walking direction of the last swivel move: +1 = a->h (even rank lines), -1 = h->a; a row's first point was reached from the row before
dirs = np.where(FR[:, 1] % 2 == 0, 1.0, -1.0)
first = ((FR[:, 1] % 2 == 0) & (FR[:, 0] == 0)) | ((FR[:, 1] % 2 == 1) & (FR[:, 0] == 8))
dirs[first] = -dirs[first]; dirs[(FR[:, 0] == 0) & (FR[:, 1] == 0)] = 0.0
# the tip centre in the fixed jaw's body frame (rigid): from the first pose
LOWEST = False
gb = pm.geom_bodyid[gids[0]]
def body(q5):
    for a, v in zip(rb["qadr"][:5], q5):
        d.qpos[a] = v
    mujoco.mj_kinematics(pm, d)
    return d.xpos[gb].copy(), d.xmat[gb].reshape(3, 3).copy()
c0 = tip(Q[0]) / 1000.0
p0, R0 = body(Q[0]); c_body = R0.T @ (np.asarray(tw.to_scene(c0) if hasattr(tw, "to_scene") else c0) - p0)
def tips(par):
    dq = np.array([0.0, par[0], par[1], par[2], 0.0])
    out = []
    for q, s in zip(Q, dirs):
        qq = q + dq; qq[0] += par[3] * s
        p, Rb = body(qq); out.append(tw.from_scene(p + Rb @ c_body) * 1000.0)
    return np.array(out)
def kabsch(T):
    cb, ct = B.mean(0), T.mean(0)
    U, S, Vt = np.linalg.svd((B - cb).T @ (T - ct)); D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))]); R = Vt.T @ D @ U.T
    return R, ct - R @ cb
def resid(par):
    T = tips(par); R, t = kabsch(T); return (T - (B @ R.T + t)).ravel()
def report(name, par):
    r = resid(par).reshape(-1, 3); e = np.hypot(r[:, 0], r[:, 1])
    print(f"{name}: xy rms {np.sqrt((e ** 2).mean()):.1f} mm, max {e.max():.1f} mm, z rms {np.sqrt((r[:, 2] ** 2).mean()):.1f} mm")
    return r
p0_ = np.zeros(4)
r0 = report("model as it is      ", p0_)
check = tips(p0_); print("  (tip check vs jawtip:", np.round(np.abs(check[5] - tip(Q[5])).max(), 2), "mm)")
fit = least_squares(resid, p0_, x_scale=0.01, diff_step=1e-3)
r1 = report("joint offsets + play", fit.x)
print("  shoulder_lift %+.2f deg, elbow_flex %+.2f deg, wrist_flex %+.2f deg, swivel play %+.2f deg each way" % tuple(np.degrees(fit.x)))
only_b = least_squares(lambda p: resid(np.r_[0, 0, 0, p[0]]), [0.0], x_scale=0.01, diff_step=1e-3)
report("play only           ", np.r_[0, 0, 0, only_b.x[0]]); print("  play only: %+.2f deg" % np.degrees(only_b.x[0]))
only_o = least_squares(lambda p: resid(np.r_[p, 0.0]), np.zeros(3), x_scale=0.01, diff_step=1e-3)
report("offsets only        ", np.r_[only_o.x, 0.0])
mid = (FR[:, 0] > 0) & (FR[:, 0] < 8)
for nm, m in (("a->h", mid & (dirs > 0)), ("h->a", mid & (dirs < 0))):
    print(f"  after the full fit, {nm} rows: mean residual x {r1[m, 0].mean():+.1f} y {r1[m, 1].mean():+.1f} mm")
json.dump({"joint_offsets_rad": [0.0, *fit.x[:3], 0.0], "pan_play_rad": float(fit.x[3]), "dirs": dirs.tolist()}, open("calib/main42/kin_fit.json", "w"), indent=1)
