"""Fit the wrist camera mount (T_gripper<-camera) from mount_looks: per look, the camera pose from the board corners (Yuan's Perception) and the
gripper pose from FK (board model corrected 2026-12-07) give one estimate X_i = inv(T_B_grip) T_B_cam; average them; report the residuals."""
import json, sys
import numpy as np, cv2
sys.path.insert(0, "/home/jack/Desktop/chess/chess-bot-long-arm/ik_chess"); sys.path.insert(0, "/home/jack/Desktop/chess/yuan-closed-loop/src/closed_loop")
exec(open("/tmp/claude-1000/-home-jack-Desktop-chess/f7a97b5f-b4d2-4053-91ab-b5528837ff2a/scratchpad/view.py").read().split("for k in json.load")[0])
from perceive import Perception
R_dir = sys.argv[1]
looks = json.load(open(R_dir + "/mount_looks.json"))
meta = json.load(open("/home/jack/Desktop/chess/yuan-closed-loop/out/hf4/run_meta.json"))
K = np.array(meta["K"], float)
per = Perception("weights/board-corners-v1/board_corners_v1.pt", "/home/jack/Desktop/chess/yuan-closed-loop/weights/pose_v2_set42.pt", K, s, dev="cpu",
                 yolo_base="yolo11s-pose.yaml", colour_sign=1.0)
per.rms_max, per.fk_gate = 3.0, 0.045
X_old = np.asarray(ses.mount, float)
Xs, rows = [], []
for k in looks:
    q = np.asarray(k["q"], float)
    T_Bc_fk = inv(T_RB) @ ses.cam_pose(q[:5])
    T_Bg = T_Bc_fk @ inv(X_old)
    img = cv2.imread(f"{R_dir}/{k['image']}")
    bp = per.board_pose(img, T_Bc_fk)
    if not bp.get("ok"):
        print(f"{k['square']} {k['dyaw']:+4.0f}: no pose ({str(bp.get('why'))[:90]})"); continue
    T_Bc = np.asarray(bp["T"], float)
    X = inv(T_Bg) @ T_Bc
    Xs.append(X)
    d = (T_Bc[:3, 3] - T_Bc_fk[:3, 3]) * 1000
    rows.append((k["square"], k["dyaw"], k["heading_deg"], bp.get("n", len(bp.get("ids", [])) if bp.get("ids") is not None else 0), bp.get("rms_px"), d))
    print(f"{k['square']} {k['dyaw']:+4.0f} (heading {k['heading_deg']:.0f}): pose from {bp.get('mode','?')}, rms {bp.get('rms_px', float('nan')):.2f} px; camera vision - FK (board frame) {np.round(d,1).tolist()} mm")
if len(Xs) < 3:
    sys.exit(f"only {len(Xs)} usable looks")
t = np.mean([X[:3, 3] for X in Xs], 0)
U, S_, Vt = np.linalg.svd(sum(X[:3, :3] for X in Xs)); Rm = U @ Vt
if np.linalg.det(Rm) < 0: U[:, -1] *= -1; Rm = U @ Vt
X_new = np.eye(4); X_new[:3, :3], X_new[:3, 3] = Rm, t
dt = (X_new[:3, 3] - X_old[:3, 3]) * 1000
dR = np.degrees(np.arccos(np.clip((np.trace(X_old[:3, :3].T @ Rm) - 1) / 2, -1, 1)))
print(f"\nmount change: translation {np.round(dt, 1).tolist()} mm (gripper frame), rotation {dR:.2f} deg, from {len(Xs)} looks")
# residuals: each look's camera position predicted with the NEW mount vs vision
res = []
for X, k in zip(Xs, [r for r in looks]):
    pass
res = [np.linalg.norm((X[:3, 3] - t) * 1000) for X in Xs]
angs = [np.degrees(np.arccos(np.clip((np.trace(Rm.T @ X[:3, :3]) - 1) / 2, -1, 1))) for X in Xs]
print(f"per-look spread of the mount estimate: position {np.round(res,1).tolist()} mm (rms {np.sqrt(np.mean(np.square(res))):.1f}), rotation {np.round(angs,2).tolist()} deg")
np.save(R_dir + "/mount_new.npy", X_new)

# ---- joint fit: T_Bc_meas ~= C(c, psi) . T_Bg . X_old . D(dX)   (C: a board-frame shift/yaw, D: the mount correction, 6 dof)
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot
TBg, TBc = [], []
for k in looks:
    q = np.asarray(k["q"], float)
    T_Bc_fk = inv(T_RB) @ ses.cam_pose(q[:5]); T_Bg_ = T_Bc_fk @ inv(X_old)
    bp = per.board_pose(cv2.imread(f"{R_dir}/{k['image']}"), T_Bc_fk)
    if bp.get("ok"):
        TBg.append(T_Bg_); TBc.append(np.asarray(bp["T"], float))
def mk(v):
    D = np.eye(4); D[:3, :3] = Rot.from_rotvec(v[3:6]).as_matrix(); D[:3, 3] = v[:3]
    Cb = np.eye(4); c, s_ = np.cos(v[8]), np.sin(v[8]); Cb[:2, :2] = [[c, -s_], [s_, c]]; Cb[:3, 3] = [v[6], v[7], v[9]]
    return D, Cb
def resid(v, with_board=True):
    D, Cb = mk(v if with_board else np.r_[v[:6], 0, 0, 0, 0])
    r = []
    for g, m in zip(TBg, TBc):
        P = Cb @ g @ X_old @ D
        r += list((P[:3, 3] - m[:3, 3]) * 1000)                                     # mm
        r += list(Rot.from_matrix(P[:3, :3].T @ m[:3, :3]).as_rotvec() * 180 / np.pi)  # deg (1 deg ~ 1 mm weight)
    return np.array(r)
for wb in (False, True):
    x0 = np.zeros(10)
    sol = least_squares(lambda v: resid(v, wb), x0)
    r = resid(sol.x, wb).reshape(-1, 6)
    pos = np.linalg.norm(r[:, :3], axis=1); ang = np.linalg.norm(r[:, 3:], axis=1)
    v = sol.x
    print(f"\n{'mount + board offset' if wb else 'mount only'}: mount shift {np.round(v[:3]*1000,1).tolist()} mm, mount rotation {np.degrees(np.linalg.norm(v[3:6])):.2f} deg"
          + (f" | board offset dx {v[6]*1000:+.1f} dy {v[7]*1000:+.1f} dz {v[9]*1000:+.1f} mm, yaw {np.degrees(v[8]):+.2f} deg" if wb else "")
          + f" | residual camera position {np.sqrt((pos**2).mean()):.1f} mm rms (max {pos.max():.1f}), angle {np.sqrt((ang**2).mean()):.2f} deg rms")
    if wb:
        D, Cb = mk(v)
        np.save(R_dir + "/mount_new_joint.npy", X_old @ D)
        print("per look camera position residual:", np.round(pos, 1).tolist())

# ---- joint fit: T_Bc_meas ~= C(c, psi) . T_Bg . X_old . D(dX)   (C: a board-frame shift/yaw, D: the mount correction, 6 dof)
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot
TBg, TBc = [], []
for k in looks:
    q = np.asarray(k["q"], float)
    T_Bc_fk = inv(T_RB) @ ses.cam_pose(q[:5]); T_Bg_ = T_Bc_fk @ inv(X_old)
    bp = per.board_pose(cv2.imread(f"{R_dir}/{k['image']}"), T_Bc_fk)
    if bp.get("ok"):
        TBg.append(T_Bg_); TBc.append(np.asarray(bp["T"], float))
def mk(v):
    D = np.eye(4); D[:3, :3] = Rot.from_rotvec(v[3:6]).as_matrix(); D[:3, 3] = v[:3]
    Cb = np.eye(4); c, s_ = np.cos(v[8]), np.sin(v[8]); Cb[:2, :2] = [[c, -s_], [s_, c]]; Cb[:3, 3] = [v[6], v[7], v[9]]
    return D, Cb
def resid(v, with_board=True):
    D, Cb = mk(v if with_board else np.r_[v[:6], 0, 0, 0, 0])
    r = []
    for g, m in zip(TBg, TBc):
        P = Cb @ g @ X_old @ D
        r += list((P[:3, 3] - m[:3, 3]) * 1000)                                     # mm
        r += list(Rot.from_matrix(P[:3, :3].T @ m[:3, :3]).as_rotvec() * 180 / np.pi)  # deg (1 deg ~ 1 mm weight)
    return np.array(r)
for wb in (False, True):
    x0 = np.zeros(10)
    sol = least_squares(lambda v: resid(v, wb), x0)
    r = resid(sol.x, wb).reshape(-1, 6)
    pos = np.linalg.norm(r[:, :3], axis=1); ang = np.linalg.norm(r[:, 3:], axis=1)
    v = sol.x
    print(f"\n{'mount + board offset' if wb else 'mount only'}: mount shift {np.round(v[:3]*1000,1).tolist()} mm, mount rotation {np.degrees(np.linalg.norm(v[3:6])):.2f} deg"
          + (f" | board offset dx {v[6]*1000:+.1f} dy {v[7]*1000:+.1f} dz {v[9]*1000:+.1f} mm, yaw {np.degrees(v[8]):+.2f} deg" if wb else "")
          + f" | residual camera position {np.sqrt((pos**2).mean()):.1f} mm rms (max {pos.max():.1f}), angle {np.sqrt((ang**2).mean()):.2f} deg rms")
    if wb:
        D, Cb = mk(v)
        np.save(R_dir + "/mount_new_joint.npy", X_old @ D)
        print("per look camera position residual:", np.round(pos, 1).tolist())
