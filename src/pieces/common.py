# ruff: noqa: E741, SIM115, B007, B905, F841
"""Shared geometry/label helpers for the synthetic pieces pipeline (numpy + cv2 only).

Board frame: squares as unit, a1 outer corner = (0,0), +x files a->h, +y ranks 1->8 (same as src/board/geometry.py).
The renderer's world frame is the board frame shifted by (-4,-4,0), with z up out of the board.
Grid line indices: g[j, i] = image point of board-frame (i, j), i = file line 0..8, j = rank line 0..8.
"""

import numpy as np

CLASSES = ["empty", "P", "N", "B", "R", "Q", "K"]  # piece TYPE only; side is predicted separately
PT = {"P": 1, "N": 2, "B": 3, "R": 4, "Q": 5, "K": 6}


def project(r, X):
    """X: (n,3) points in the renderer world frame -> (n,2) image px (no lens distortion)."""
    K, R, t = np.array(r["K"]), np.array(r["R"]), np.array(r["t"])
    Pc = np.asarray(X, float).reshape(-1, 3) @ R.T + t
    uv = Pc @ K.T
    return uv[:, :2] / uv[:, 2:3]


def board_to_world(xy, z=0.0):
    xy = np.asarray(xy, float).reshape(-1, 2)
    return np.c_[xy[:, 0] - 4, xy[:, 1] - 4, np.full(len(xy), z)]


def grid_points_img(r):
    xs, ys = np.meshgrid(np.arange(9), np.arange(9))
    pts = np.c_[xs.ravel(), ys.ravel()].astype(float)
    return project(r, board_to_world(pts)).reshape(9, 9, 2)


def square_labels(r):
    """type[64] (0 empty, 1..6 P N B R Q K), side[64] (-1 empty, 0 white-slot, 1 black-slot); index r*8+f."""
    typ = np.zeros(64, np.int64)
    side = -np.ones(64, np.int64)
    for p in r["pieces"]:
        typ[p["r"] * 8 + p["f"]] = PT[p["t"]]
        side[p["r"] * 8 + p["f"]] = p["side"]
    return typ, side
