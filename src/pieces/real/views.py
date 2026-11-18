# ruff: noqa: SIM115
"""Generate new camera views of a REAL ChessReD2K training photo, with exact board-plane labels.

Camera model: pinhole, f from the corner-based estimate (angles json), principal point at the image centre, board plane z=0 in
board units (squares; a1 outer corner = (0,0), +x files, +y ranks, board centre (4,4)). A requested view = (elevation, azimuth,
distance) around the board centre, same f. The labels of a generated view are the board plane projected through the requested
camera (corners, 81 grid points); the FEN never changes. Methods:
  homography : plain perspective warp of the board plane (control: exact labels, pieces are skewed, nothing hallucinated)
  depth      : monocular depth (see depth_views.py) anchored to the board plane, reprojected, holes inpainted
"""

import json
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, "..", "..", "board"), os.path.join(HERE, "..", "..", "data")]
from geometry import OUTER, apply_h, h_from_corners

LATTICE = np.array([[i, j] for j in range(9) for i in range(9)], np.float64)
ANG = {a["iid"]: a for a in json.load(open("results/pieces/real/chessred2k_angles.json"))}


def cam_pose(elev, az, dist_sq, centre=(4.0, 4.0, 0.0)):
    """World->camera (R, C): camera centre C (board units) at elevation/azimuth/distance from the board centre, looking at it.
    az: 0 = behind White (rank-1 side), 90 = h-file side (same convention as angles_chessred.py)."""
    e, a = np.radians(elev), np.radians(az)
    rel = np.array([np.sin(a) * np.cos(e), -np.cos(a) * np.cos(e), np.sin(e)]) * dist_sq
    C = np.asarray(centre, float) + rel
    z = -rel / np.linalg.norm(rel)
    h = np.array([-np.sin(a), np.cos(a), 0.0])  # horizontal direction of travel from camera to board
    x = np.array([h[1], -h[0], 0.0])
    y = np.cross(z, x)
    return np.stack([x, y, z]), C


def plane_h(K, R, C):
    """Board (u, v) -> pixel homography for the plane z=0."""
    t = -R @ C
    return K @ np.stack([R[:, 0], R[:, 1], t], 1)


def source_cam(iid, corners, f, size):
    """Source camera from its homography (same decomposition as angles_chessred.py), for the scale of the board."""
    c = corners - size / 2
    H = h_from_corners(c)
    H = H / np.linalg.norm(H[:, 0])
    M = np.diag([1 / f, 1 / f, 1]) @ H
    lam = (np.linalg.norm(M[:, 0]) + np.linalg.norm(M[:, 1])) / 2
    r1, r2, t = M[:, 0] / lam, M[:, 1] / lam, M[:, 2] / lam
    if t[2] < 0:
        r1, r2, t = -r1, -r2, -t
    R = np.stack([r1, r2, np.cross(r1, r2)], 1)
    return R, t  # x_cam = R @ X_board + t


def new_view_params(iid, kind, delta):
    a = ANG[iid]
    e, az, d = a["elev"], a["az"], a["dist"] * 8
    if kind == "elev":
        e = e + delta
    elif kind == "elev_abs":
        e = delta
    elif kind == "az":
        az = (az + delta) % 360
    return min(max(e, 8.0), 88.0), az, d


def homography_view(img, corners, iid, elev, az, dist_sq, f_scale=1.0):
    """img (S x S, S=1536); corners (4,2) a1,h1,h8,a8 in px of img. Returns (view, corners_new, grid_new, H_new)."""
    S = img.shape[0]
    f = ANG[iid]["f"] * 0.5 * f_scale
    K = np.array([[f, 0, S / 2], [0, f, S / 2], [0, 0, 1.0]])
    R, C = cam_pose(elev, az, dist_sq)
    Hn = plane_h(K, R, C)
    Ho = h_from_corners(corners)
    M = Hn @ np.linalg.inv(Ho)
    out = cv2.warpPerspective(img, M, (S, S), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=(0, 0, 0))
    return out, apply_h(Hn, OUTER), apply_h(Hn, LATTICE).reshape(9, 9, 2), Hn
