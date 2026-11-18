"""World, board and camera geometry for the overhead-camera placement study (issue #20).

World frame = Kripner's (third_party/vla-chess/chess/task.py): arm base at the origin facing +y, z up from the table
top, units mm. Board (u, v) frame = the one used by angle_stats.pose(): u = files a->h, v = ranks 1->8, in squares from
the a1 outer corner. Rank 8 is nearest the arm and file a is on +x, so x = (4-u)*CELL, y = BOARD_CY + (4-v)*CELL.
"""
import sys
from pathlib import Path

import numpy as np

sys.path[:0] = [str(Path(__file__).resolve().parents[2] / "board")]
from geometry import h_from_corners  # noqa: E402

import os  # noqa: E402

# BOARD_CELL=50 (env) models a bigger board: square size in mm, near edge kept at y = 114 mm like Kripner's (board centre y = 114 + 4*CELL)
CELL = float(os.environ.get("BOARD_CELL", 30.9))
# BOARD_NEAR (env, mm): distance from the arm's pan axis to the playing area's near edge; board centred on x = 0.
BOARD_NEAR = float(os.environ["BOARD_NEAR"]) if "BOARD_NEAR" in os.environ else 114.0
BOARD_CY = 238.0 if "BOARD_CELL" not in os.environ else BOARD_NEAR + 4 * CELL
BORDER_MM = float(os.environ.get("BOARD_BORDER", 0.0))   # border width around the 8x8 playing area (mm); fits include it
KING_MM = float(os.environ.get("KING_MM", 63.0))   # default king height for sweeps (63 mm at 30.9 mm squares; 95 mm for 50 mm squares)
BOARD_TOP = 23.5          # z of the playing surface above the table
W, H = 1280, 720
HFOV = 74.9               # rectified pinhole FOV of the real overhead camera
F = W / 2 / np.tan(np.radians(HFOV / 2))
K = np.array([[F, 0, W / 2], [0, F, H / 2], [0, 0, 1.0]])
DIST = (-0.4425, 0.2022)  # k1, k2 of the raw fisheye (results/kripner_calib/overhead.json), for the FOV check only
KRIPNER = dict(t=(116.0, 31.0, 392.0), look_at=(116.0, 220.0, -34.0))   # mm; model.py CAMERAS["overhead"]


def cell_xy(f, r):
    """World x, y (mm) of square centre, file f 0..7 (a..h), rank r 0..7 (1..8)."""
    return (3.5 - f) * CELL, BOARD_CY + (3.5 - r) * CELL


def uv_to_world(u, v, z=BOARD_TOP):
    u, v = np.asarray(u, float), np.asarray(v, float)
    return np.stack([(4 - u) * CELL, BOARD_CY + (4 - v) * CELL, np.full(u.shape, z)], -1)


class Cam:
    """Pinhole camera at lens position C looking at `look_at`, image up = world +z projected (as Kripner's)."""

    def __init__(self, C, look_at):
        self.C = np.asarray(C, float)
        z = np.asarray(look_at, float) - self.C
        z /= np.linalg.norm(z)
        x = np.cross(z, [0, 0, 1.0])
        x /= np.linalg.norm(x)
        y = np.cross(z, x)                  # image down (+y)
        # image up should be world-up-ish: y points down in the image, so flip to make -y ~ +z
        if y[2] > 0:
            x, y = -x, -y
        self.R = np.stack([x, y, z])
        self.t = -self.R @ self.C

    def proj(self, P, K=K, w=W, h=H):
        Pc = np.asarray(P, float).reshape(-1, 3) @ self.R.T + self.t
        return (Pc[:, :2] / Pc[:, 2:3]) @ K[:2, :2].T + K[:2, 2], Pc[:, 2]

    def proj_distorted(self, P):
        """Projection through the raw lens (radial k1,k2), used only for the in-frame check."""
        Pc = np.asarray(P, float).reshape(-1, 3) @ self.R.T + self.t
        xy = Pc[:, :2] / Pc[:, 2:3]
        r2 = (xy ** 2).sum(1, keepdims=True)
        xy = xy * (1 + DIST[0] * r2 + DIST[1] * r2 ** 2)
        return xy @ K[:2, :2].T + K[:2, 2], Pc[:, 2]

    def elev_tilt(self):
        return float(np.degrees(np.arcsin(-self.R[2, 2] * -1)) if False else np.degrees(np.arcsin(-self.R[2, 2])))


def pose_from_corners(c, w, h, f=None):
    """Same as angle_stats.pose(): camera elevation and azimuth (deg) about the board centre, from oriented corners
    a1,h1,h8,a8 in px. Used so every simulated placement is binned exactly like the measured accuracy curve."""
    c = np.asarray(c, float) - [w / 2, h / 2]
    Hm = h_from_corners(c)
    Hm = Hm / np.linalg.norm(Hm[:, 0])
    h1, h2 = Hm[:, 0], Hm[:, 1]
    M = np.diag([1 / f, 1 / f, 1]) @ Hm
    lam = (np.linalg.norm(M[:, 0]) + np.linalg.norm(M[:, 1])) / 2
    r1, r2, t = M[:, 0] / lam, M[:, 1] / lam, M[:, 2] / lam
    if t[2] < 0:
        r1, r2, t = -r1, -r2, -t
    R = np.c_[r1, r2, np.cross(r1, r2)]
    rel = -R.T @ t - [4, 4, 0]
    return float(np.degrees(np.arctan2(abs(rel[2]), np.hypot(rel[0], rel[1])))), float(np.degrees(np.arctan2(rel[0], -rel[1])) % 360)


def board_corners_px(cam):
    uv = np.array([[0, 0], [8, 0], [8, 8], [0, 8]], float)
    return cam.proj(uv_to_world(uv[:, 0], uv[:, 1]))[0]


if __name__ == "__main__":
    cam = Cam(KRIPNER["t"], KRIPNER["look_at"])
    print("optical-axis tilt", cam.elev_tilt())
    print("pose() elev, az:", pose_from_corners(board_corners_px(cam), W, H, F))
    print("corners px", board_corners_px(cam).round(0).tolist())


def cam_from_corners(c, w, h, f):
    """World-frame Cam (mm, our board frame) reproducing a real photo's camera POSITION from oriented corners a1,h1,h8,a8.
    Visible fractions depend only on the camera centre, so aim (board centre) and focal are free."""
    c = np.asarray(c, float) - [w / 2, h / 2]
    Hm = h_from_corners(c)
    Hm = Hm / np.linalg.norm(Hm[:, 0])
    M = np.diag([1 / f, 1 / f, 1]) @ Hm
    lam = (np.linalg.norm(M[:, 0]) + np.linalg.norm(M[:, 1])) / 2
    r1, r2, t = M[:, 0] / lam, M[:, 1] / lam, M[:, 2] / lam
    if t[2] < 0:
        r1, r2, t = -r1, -r2, -t
    R = np.c_[r1, r2, np.cross(r1, r2)]
    rel = -R.T @ t - [4, 4, 0]                  # camera centre, squares, a1-outer-corner frame minus (4,4,0)
    C = np.array([-rel[0] * CELL, BOARD_CY - rel[1] * CELL, BOARD_TOP + abs(rel[2]) * CELL])
    return Cam(C, [0.0, BOARD_CY, BOARD_TOP])
