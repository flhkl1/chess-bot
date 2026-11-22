"""Kripner wrist frames -> board canvas via FK (issue #21, evaluation 5b). Frames: wrist_frames.py output (ep###_<tag>.jpg at stage-relative times). Per frame: the 5 arm joints of
observation.state at that time (calibrated degrees -> URDF rad via vla-chess arm.mapping), src/robot/wrist_cam.board_to_camera with the board at (0, 0.238) m and yaw YAW, the raw frame is
undistorted to rectified_K, the 4 outer board corners are projected into it, and the frame is rectified with the same canvas / upright-crop path as the overhead photos."""
import glob
import json
import os
import sys

import cv2
import numpy as np
import pyarrow.parquet as pq

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, ".."), os.path.join(HERE, "..", ".."), os.path.join(HERE, "..", "..", "robot"), "/home/andrew/berkeley/cs180/final_project/chess-bot/third_party/vla-chess"]
import wrist_cam as W
from arm.mapping import urdf_from_deg

R = "data/kripner_real"
SQ = 30.9
CENTER = (0.0, 0.238)
TAGS = {"p-0.3": (0, -0.3), "p+0.3": (0, 0.3), "p+0.6": (0, 0.6), "c-0.2": (1, -0.2)}


def frame_state(ep, tag):
    """(joint state in URDF rad (5,), time in episode) for a frame saved by wrist_frames.py"""
    meta = pq.read_table(glob.glob(f"{R}/meta/episodes/chunk-000/*.parquet")[0]).to_pandas()
    m = meta[meta.episode_index == ep].iloc[0]
    d = pq.read_table(f"{R}/data/chunk-000/file-{m['data/file_index']:03d}.parquet", columns=["episode_index", "language_persistent", "observation.state", "frame_index"]).to_pandas()
    e = d[d.episode_index == ep]
    marks = {s["content"].split()[0] + s["content"].split()[1]: s["timestamp"] for s in e["language_persistent"].iloc[0]}
    base = next(v for k, v in marks.items() if k.startswith("Pickup" if TAGS[tag][0] == 0 else "Carry"))  # same key rule as wrist_frames.py
    t = max(base + TAGS[tag][1], 0)
    i = min(int(round(t * 30)), len(e) - 1)
    deg = np.asarray(e["observation.state"].iloc[i], float)
    return np.asarray(urdf_from_deg(deg[:6])[0], float), t


_MAPS = {}


def undistort(img):
    K, dist, (w, h) = W.raw_intrinsics()
    if img.shape[1] != w:
        img = cv2.resize(img, (w, h))
    if "m" not in _MAPS:
        Kn = W.rectified_K(w, h)
        _MAPS["m"] = (cv2.initUndistortRectifyMap(K, dist, None, Kn, (w, h), cv2.CV_32FC1), Kn)
    (m1, m2), Kn = _MAPS["m"]
    return cv2.remap(img, m1, m2, cv2.INTER_LINEAR), Kn


def corners_px(q, yaw, Kn, size):
    """outer corners a1,h1,h8,a8 (board frame, mm) -> pixels of the rectified wrist image"""
    T = W.board_to_camera(q, CENTER, yaw)
    c = np.array([[-4, -4, 0], [4, -4, 0], [4, 4, 0], [-4, 4, 0]], float) * SQ
    uv, z = W.project(c, T, Kn, size)
    return uv, z, T


if __name__ == "__main__":
    SP, out = sys.argv[1], sys.argv[2]
    os.makedirs(out, exist_ok=True)
    for ep, tag in [(0, "p+0.3"), (0, "p+0.6"), (5, "p+0.3"), (5, "p+0.6"), (8, "p+0.3"), (12, "p+0.6")]:
        im = cv2.imread(f"{SP}/ep{ep:03d}_{tag}.jpg")
        und, Kn = undistort(im)
        q, t = frame_state(ep, tag)
        for yaw in (0, 180):
            uv, z, T = corners_px(q, yaw, Kn, (1280, 720))
            vis = und.copy()
            # lattice lines
            for k in range(9):
                a = np.array([[-4 * SQ + k * SQ, -4 * SQ, 0], [-4 * SQ + k * SQ, 4 * SQ, 0]])
                b = np.array([[-4 * SQ, -4 * SQ + k * SQ, 0], [4 * SQ, -4 * SQ + k * SQ, 0]])
                for pts in (a, b):
                    p, zz = W.project(pts, T, Kn, (1280, 720))
                    if (zz > 0).all():
                        cv2.line(vis, tuple(int(x) for x in p[0]), tuple(int(x) for x in p[1]), (0, 255, 0), 1)
            cv2.imwrite(f"{out}/ov_{ep}_{tag}_yaw{yaw}.jpg", cv2.resize(vis, (640, 360)))
        print(ep, tag, "t", round(t, 2), "q", np.round(q, 2))


# ---------------------------------------------------------------- pose refinement from the checker pattern
_g = (np.arange(5) - 2) * 0.12  # sample offsets inside a square (in squares)
_FF, _RR = np.meshgrid(np.arange(8), np.arange(8))
PAT = np.where((_FF + _RR) % 2 == 0, -1.0, 1.0).ravel()  # dark a1 = -1 (board frame: f along files, r along ranks), index r*8+f


def cell_points():
    """(64,25,3) board-frame mm sample points inside every square (z = 0)"""
    P = np.zeros((64, 25, 3))
    for s in range(64):
        r, f = divmod(s, 8)
        gx, gy = np.meshgrid(_g, _g)
        P[s, :, 0] = ((f - 3.5) + gx.ravel()) * SQ
        P[s, :, 1] = ((r - 3.5) + gy.ravel()) * SQ
    return P


CP = cell_points()


def pattern_score(gray, q, cx, cy, yaw, Kn, xmax_frac=0.6):
    T = W.board_to_camera(q, (cx, cy), yaw)
    uv, z = W.project(CP.reshape(-1, 3), T, Kn, (gray.shape[1], gray.shape[0]))
    uv = uv.reshape(64, 25, 2)
    ok = (z.reshape(64, 25) > 0).all(1) & (uv[..., 0] > 3).all(1) & (uv[..., 0] < xmax_frac * gray.shape[1]).all(1) & (uv[..., 1] > 3).all(1) & (uv[..., 1] < gray.shape[0] - 3).all(1)
    if ok.sum() < 10:
        return -2.0
    x = np.clip(uv[ok, :, 0].round().astype(int), 0, gray.shape[1] - 1)
    y = np.clip(uv[ok, :, 1].round().astype(int), 0, gray.shape[0] - 1)
    lum = gray[y, x].mean(1)
    pat = PAT[ok]
    lum = lum - lum.mean()
    return float((lum * pat).sum() / (np.linalg.norm(lum) * np.linalg.norm(pat) + 1e-9))


def fit_pose(und, q, yaw0=180.0, rng_mm=60, step=6):
    """grid search of the board centre offset (mm) and yaw offset (deg) around the FK pose; returns (cx, cy, yaw, score, score at the FK pose)"""
    gray = cv2.GaussianBlur(cv2.cvtColor(und, cv2.COLOR_BGR2GRAY), (0, 0), 2).astype(float)
    Kn = W.rectified_K(und.shape[1], und.shape[0])
    s0 = pattern_score(gray, q, CENTER[0], CENTER[1], yaw0, Kn)
    best = (-3, 0, 0, 0)
    for dx in np.arange(-rng_mm, rng_mm + 1, step):
        for dy in np.arange(-rng_mm, rng_mm + 1, step):
            for dyaw in np.arange(-30, 31, 3):
                s = pattern_score(gray, q, CENTER[0] + dx * 1e-3, CENTER[1] + dy * 1e-3, yaw0 + dyaw, Kn)
                if s > best[0]:
                    best = (s, dx, dy, dyaw)
    s, dx, dy, dyaw = best
    for _ in range(2):  # local refinement
        for ddx in (-3, 0, 3):
            for ddy in (-3, 0, 3):
                for dd in (-1.5, 0, 1.5):
                    s2 = pattern_score(gray, q, CENTER[0] + (dx + ddx) * 1e-3, CENTER[1] + (dy + ddy) * 1e-3, yaw0 + dyaw + dd, Kn)
                    if s2 > s:
                        s, bdx, bdy, bd = s2, dx + ddx, dy + ddy, dyaw + dd
                        best = (s, bdx, bdy, bd)
        s, dx, dy, dyaw = best
    return CENTER[0] + dx * 1e-3, CENTER[1] + dy * 1e-3, yaw0 + dyaw, s, s0
