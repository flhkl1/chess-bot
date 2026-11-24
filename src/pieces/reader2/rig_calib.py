"""Project the calibrated board corners (calib/board_model.json, robot frame) into a rig camera.
Corner order a1,h1,h8,a8. Raw (distorted) image pixels are returned; undistort with cv2.undistort and K, dist."""
import json
import numpy as np
import cv2


def load(calib_dir):
    bm = json.load(open(f"{calib_dir}/board_model.json"))
    ex = {e["name"]: e for e in json.load(open(f"{calib_dir}/extrinsics_overhead.json"))}
    return bm, ex


def board_pts(bm, n=8):
    """(9x9 grid corners, robot frame mm), index [r][f] = rank r, file f corner lattice."""
    a1, h1, a8 = (np.array(bm["corners_mm"][k]) for k in ("a1", "h1", "a8"))
    f = (h1 - a1) / 8
    r = (a8 - a1) / 8
    return np.array([[a1 + i * f + j * r for i in range(9)] for j in range(9)])


def project(P, e, raw=True):
    T = np.linalg.inv(np.array(e["T_rc"]))  # T_rc = camera pose in the robot frame
    K = np.array(e["K"])
    X = (T[:3, :3] @ P.reshape(-1, 3).T + T[:3, 3:4]).T
    rv = np.zeros(3)
    pts, _ = cv2.projectPoints(X, rv, np.zeros(3), K, np.array(e["dist"]) if raw else np.zeros(5))
    return pts.reshape(-1, 2)


def corners(bm, e, raw=True):
    P = board_pts(bm)
    idx = [(0, 0), (0, 8), (8, 8), (8, 0)]  # a1,h1,h8,a8
    return project(np.array([P[j][i] for j, i in idx]), e, raw)
