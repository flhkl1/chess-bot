"""Test 5b of #21: 6-DoF pose of Kripner's wrist camera from the checker pattern of each wrist frame, instead of FK alone (which is off ~10-15 deg and ~1 square).
Per frame (wrist_frames.py output ep###_<tag>.jpg + the joint state): undistort, then maximise the checker-pattern correlation over the 6 camera-pose parameters (Powell) from several
starts (FK pose shifted by whole squares, yaw 0/180). Writes fitted T_cam<-board per frame and the FK-vs-fit pose error.
  python wrist_pnp.py FRAMES_DIR OUT.json            (cwd = data checkout with data/kripner_real; ~1 s per frame)
"""
import glob
import json
import os
import sys

import cv2
import numpy as np
from scipy.optimize import minimize

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", ".."), os.path.join(HERE, "..", "..", "robot"), "/home/andrew/berkeley/cs180/final_project/chess-bot/third_party/vla-chess"]
import wrist_cam as W
import wrist_king as K

SZ = (640, 360)
KN = W.rectified_K(*SZ)
XMAX = 0.6  # right 40% of the frame holds the gripper jaws


def prep(im):
    und, _ = K.undistort(im)
    g = cv2.resize(cv2.GaussianBlur(cv2.cvtColor(und, cv2.COLOR_BGR2GRAY), (0, 0), 2), SZ, interpolation=cv2.INTER_AREA).astype(float)
    return g


def score_T(g, T, min_sq=8):
    """pattern correlation of the squares fully inside the left XMAX of the image for the board->camera transform T (board mm -> camera m); -2 if too few squares"""
    uv, z = W.project(K.CP.reshape(-1, 3), T, KN, SZ)
    uv = uv.reshape(64, 25, 2)
    ok = (z.reshape(64, 25) > 0).all(1) & (uv[..., 0] > 2).all(1) & (uv[..., 0] < XMAX * SZ[0]).all(1) & (uv[..., 1] > 2).all(1) & (uv[..., 1] < SZ[1] - 2).all(1)
    if ok.sum() < min_sq:
        return -2.0, int(ok.sum())
    x = np.clip(uv[ok, :, 0].round().astype(int), 0, SZ[0] - 1)
    y = np.clip(uv[ok, :, 1].round().astype(int), 0, SZ[1] - 1)
    lum = g[y, x].mean(1)
    pat = K.PAT[ok]
    lum = lum - lum.mean()
    return float((lum * pat).sum() / (np.linalg.norm(lum) * np.linalg.norm(pat) + 1e-9)), int(ok.sum())


def rigid(T):
    return T[:3, :3] * 1e3, T[:3, 3]


def build(R, t):
    T = np.eye(4)
    T[:3, :3] = R * 1e-3
    T[:3, 3] = t
    return T


def apply_delta(T0, d):
    """d = (rx, ry, rz deg, tx, ty, tz mm) in the camera frame"""
    Rd = cv2.Rodrigues(np.deg2rad(d[:3]).reshape(3, 1))[0]
    R, t = rigid(T0)
    return build(Rd @ R, Rd @ t + np.asarray(d[3:]) * 1e-3)


def pose_err(Ta, Tb):
    """(translation mm of the camera centre, rotation deg) between two board->camera transforms"""
    Ra, ta = rigid(Ta)
    Rb, tb = rigid(Tb)
    ca, cb = -Ra.T @ ta * 1e3, -Rb.T @ tb * 1e3  # camera centres in board mm
    ang = np.degrees(np.arccos(np.clip((np.trace(Ra @ Rb.T) - 1) / 2, -1, 1)))
    return float(np.linalg.norm(ca - cb)), float(ang)


def fit_frame(g, q, T_fk, starts_sq=(-2, -1, 0, 1, 2), tol=0.1):
    """Checker patterns repeat (shift by 2 squares, 180 deg turn look the same), so the best correlation alone is ambiguous: refine the 8 best starts, keep every fit within `tol`
    of the best correlation, and take the one whose pose is closest to the FK pose (the prior)."""
    starts = []
    for yaw in (180.0, 0.0):
        for dx in starts_sq:
            for dy in starts_sq:
                T = W.board_to_camera(q, (K.CENTER[0] + dx * K.SQ * 1e-3, K.CENTER[1] + dy * K.SQ * 1e-3), yaw)
                starts.append((score_T(g, T)[0], T))
    starts.sort(key=lambda a: -a[0])
    fits = []
    for s0, T in starts[:8]:
        f = lambda d: -score_T(g, apply_delta(T, d))[0]  # noqa: E731
        r = minimize(f, np.zeros(6), method="Powell", options={"xtol": 1e-2, "ftol": 1e-5, "maxiter": 6000})
        fits.append((-r.fun, apply_delta(T, r.x)))
    top = max(f[0] for f in fits)
    cand = [f for f in fits if f[0] >= top - tol]
    cand.sort(key=lambda f: pose_err(T_fk, f[1])[0])
    return cand[0][0], cand[0][1], top, len(cand)


if __name__ == "__main__":
    SP, out = sys.argv[1], sys.argv[2]
    rows = []
    for fp in sorted(glob.glob(f"{SP}/ep*_*.jpg")):
        b = os.path.basename(fp)[:-4]
        ep, tag = int(b[2:5]), b[6:]
        q, t = K.frame_state(ep, tag)
        g = prep(cv2.imread(fp))
        T_fk = W.board_to_camera(q, K.CENTER, 180.0)
        s_fk = score_T(g, T_fk)[0]
        s, T, top, ncand = fit_frame(g, q, T_fk)
        n = score_T(g, T)[1]
        te, re_ = pose_err(T_fk, T)
        rows.append({"ep": ep, "tag": tag, "q": q.tolist(), "score_fk": s_fk, "score_fit": s, "n_sq": n, "T_fit": T.tolist(), "T_fk": T_fk.tolist(), "fk_err_mm": te, "fk_err_deg": re_, "top_score": top, "n_cand": ncand})
        print(b, f"score fk {s_fk:.2f} fit {s:.2f} n {n}  FK error {te:.0f} mm {re_:.1f} deg", flush=True)
    json.dump(rows, open(out, "w"))
