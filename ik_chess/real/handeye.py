"""Wrist camera hand-eye calibration (MANDATORY before wrist-guided grasps, issue #21).

Why: the FK-only projection of the wrist camera on the real arm was off by ~10-15 deg / about one square. The mount
(src/robot/wrist_cam.MOUNTS) is a CAD/fitted guess; this solves T_gripper<-camera from the arm's own data.
Method: a ChArUco board (calib/charuco_7x5_30mm_*.pdf, printed at 100 %) lies FIXED on the table. Hand-guide the
arm (torque off) to 15-25 varied poses that see the board; for each, record the joints and one wrist frame.
PnP gives T_cam<-target, the twin's FK gives T_base<-gripper, `cv2.calibrateHandEye` gives T_gripper<-cam.
Verification: with the solved mount, the board pose in the base frame must be the SAME in all views; we project the
board corners with the fused pose into every frame and report the pixel / mm RMS (accept: < 3 px, about 2 mm).
FK comes from the twin's MJCF (the EXTENDED arm), not from src/robot/wrist_cam's stock URDF."""
from __future__ import annotations

import json
import time
from pathlib import Path

import numpy as np


def _T(R, t):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, np.reshape(t, 3)
    return T


def gripper_pose(kin, q5) -> np.ndarray:
    """T_base<-gripper (m) from the twin's kinematics."""
    kin.fk(np.asarray(q5, float)[:5])
    return _T(kin.d.xmat[kin.gbody].reshape(3, 3).copy(), kin.d.xpos[kin.gbody].copy())


def pnp(obj, img, K, dist):
    import cv2
    ok, rv, tv = cv2.solvePnP(np.asarray(obj, np.float64), np.asarray(img, np.float64), K, dist,
                              flags=cv2.SOLVEPNP_IPPE if np.ptp(obj[:, 2]) < 1e-9 else cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise RuntimeError("PnP failed")
    proj = cv2.projectPoints(np.asarray(obj, np.float64), rv, tv, K, dist)[0].reshape(-1, 2)
    return _T(cv2.Rodrigues(rv)[0], tv), float(np.sqrt(np.mean(np.sum((proj - img) ** 2, 1))))


def _mean_pose(Ts):
    t = np.mean([T[:3, 3] for T in Ts], 0)
    M = np.mean([T[:3, :3] for T in Ts], 0)
    U, _, Vt = np.linalg.svd(M)
    return _T(U @ np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))]) @ Vt, t)


def _pose_from(x):
    import cv2
    return _T(cv2.Rodrigues(x[:3])[0], x[3:6])


def _refine(observations, Tbg, Tgc, Tbt, K):
    """Joint refinement of T_gripper<-cam and T_base<-target minimising the reprojection error of every corner."""
    import cv2
    from scipy.optimize import least_squares

    def to_x(T):
        return np.r_[cv2.Rodrigues(T[:3, :3])[0].ravel(), T[:3, 3]]

    def res(x):
        a, b = _pose_from(x[:6]), _pose_from(x[6:])
        out = []
        for o, Tb in zip(observations, Tbg):
            Tcb = np.linalg.inv(Tb @ a) @ b
            pc = (Tcb[:3, :3] @ o["obj"].T).T + Tcb[:3, 3]
            uv = (K @ pc.T).T
            out.append((uv[:, :2] / uv[:, 2:3] - o["img"]).ravel())
        return np.concatenate(out)

    sol = least_squares(res, np.r_[to_x(Tgc), to_x(Tbt)], x_scale=np.r_[np.full(3, 0.05), np.full(3, 0.005)].tolist() * 2)
    return _pose_from(sol.x[:6]), _pose_from(sol.x[6:])


def solve_hand_eye(observations, kin, K, dist, method="PARK"):
    """observations: list of dicts {q5, obj (N,3) target-frame metres, img (N,2) px}. At least 8 views with real
    variety of rotation. Returns dict with T_gripper_cam (4x4), T_base_target, per-view and overall errors."""
    import cv2
    if len(observations) < 8:
        raise ValueError(f"need >= 8 views (15-25 recommended), got {len(observations)}")
    Rg, tg, Rt, tt, Tbg, Tct = [], [], [], [], [], []
    for o in observations:
        Tb = gripper_pose(kin, o["q5"])
        Tc, rms = pnp(o["obj"], o["img"], K, dist)
        Tbg.append(Tb)
        Tct.append(Tc)
        Rg.append(Tb[:3, :3]), tg.append(Tb[:3, 3:])
        Rt.append(Tc[:3, :3]), tt.append(Tc[:3, 3:])
    m = {"PARK": cv2.CALIB_HAND_EYE_PARK, "TSAI": cv2.CALIB_HAND_EYE_TSAI, "DANIILIDIS": cv2.CALIB_HAND_EYE_DANIILIDIS}[method]
    Rgc, tgc = cv2.calibrateHandEye(Rg, tg, Rt, tt, method=m)
    Tgc = _T(Rgc, tgc)
    Tbt = _mean_pose([Tbg[i] @ Tgc @ Tct[i] for i in range(len(observations))])
    Tgc, Tbt = _refine(observations, Tbg, Tgc, Tbt, K)      # bundle adjustment on the pixel error
    per_px, per_mm = [], []
    for i, o in enumerate(observations):
        Tcb = np.linalg.inv(Tbg[i] @ Tgc) @ Tbt                  # T_cam<-target (fused)
        pc = (Tcb[:3, :3] @ o["obj"].T).T + Tcb[:3, 3]
        uv = (K @ pc.T).T
        uv = uv[:, :2] / uv[:, 2:3]
        e = np.linalg.norm(uv - o["img"], axis=1)
        per_px.append(float(np.sqrt(np.mean(e ** 2))))
        per_mm.append(float(per_px[-1] * np.mean(pc[:, 2]) / K[0, 0] * 1000))
    return dict(T_gripper_cam=Tgc, T_base_target=Tbt, rms_px=float(np.sqrt(np.mean(np.square(per_px)))),
                rms_mm=float(np.sqrt(np.mean(np.square(per_mm)))), per_view_px=per_px, method=method, n=len(observations))


def accept(result, max_px=3.0, max_mm=2.5) -> bool:
    return result["rms_px"] < max_px and result["rms_mm"] < max_mm


def save(result, path, K, dist, size, arm="extended"):
    Path(path).write_text(json.dumps(dict(
        T_gripper_cam=np.asarray(result["T_gripper_cam"]).tolist(), rms_px=result["rms_px"], rms_mm=result["rms_mm"],
        n=result["n"], method=result["method"], arm=arm, image_size=list(size), date=time.strftime("%Y-%m-%d %H:%M"),
        note="T_gripper_link<-camera, OpenCV axes, metres; pass as `mount=` to src/robot/wrist_cam or use real.wrist"), indent=1) + "\n")


def load_mount(path) -> np.ndarray:
    d = json.loads(Path(path).read_text())
    return np.array(d["T_gripper_cam"], float)


def observations_from_frames(frames_q5, board=None):
    """[(rgb_image, q5)] -> observations via ChArUco detection (src/robot/calib_charuco)."""
    import cv2
    from calib_charuco import detect, make_board
    board = board or make_board(30.0)
    out = []
    for img, q5 in frames_q5:
        c, ids = detect(cv2.cvtColor(img, cv2.COLOR_RGB2BGR), board)
        if ids is None or len(ids) < 8:
            continue
        obj, im = board.matchImagePoints(c, ids)
        out.append(dict(q5=np.asarray(q5, float), obj=obj.reshape(-1, 3).astype(np.float64) / 1000.0,
                        img=im.reshape(-1, 2).astype(np.float64)))
    return out


def overlay(image_rgb, obs, result, K, dist, kin):
    """Detected corners (red) vs corners predicted with the calibrated mount (green)."""
    import cv2
    Tbg = gripper_pose(kin, obs["q5"])
    Tcb = np.linalg.inv(Tbg @ result["T_gripper_cam"]) @ result["T_base_target"]
    pc = (Tcb[:3, :3] @ obs["obj"].T).T + Tcb[:3, 3]
    uv = (K @ pc.T).T
    uv = uv[:, :2] / uv[:, 2:3]
    out = np.ascontiguousarray(image_rgb).copy()
    for a, b in zip(obs["img"], uv):
        cv2.circle(out, tuple(int(v) for v in a), 4, (255, 0, 0), 1)
        cv2.circle(out, tuple(int(v) for v in b), 2, (0, 255, 0), -1)
        cv2.line(out, tuple(int(v) for v in a), tuple(int(v) for v in b), (255, 255, 0), 1)
    return out
