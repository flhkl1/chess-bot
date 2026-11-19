"""Camera elevation/azimuth from oriented corners (copied from the viewangle study's angle_stats.pose, same maths)."""
import sys
import numpy as np
sys.path[:0] = ["/home/andrew/berkeley/cs180/final_project/chess-bot-pieces/src/board"]
from geometry import h_from_corners  # noqa: E402

def pose(c, w, h, f=None):
    c = np.asarray(c, float) - [w / 2, h / 2]
    H = h_from_corners(c)
    H = H / np.linalg.norm(H[:, 0])
    h1, h2 = H[:, 0], H[:, 1]
    if f is None or not np.isfinite(f):
        f2 = []
        den = h1[2] * h2[2]
        if abs(den) > 1e-12:
            f2.append(-(h1[0] * h2[0] + h1[1] * h2[1]) / den)
        den = h1[2] ** 2 - h2[2] ** 2
        if abs(den) > 1e-12:
            f2.append(-(h1[0] ** 2 + h1[1] ** 2 - h2[0] ** 2 - h2[1] ** 2) / den)
        f2 = [x for x in f2 if x > 0]
        f = np.sqrt(np.median(f2)) if f2 else np.nan
        if not np.isfinite(f) or not (0.4 * max(w, h) < f < 3 * max(w, h)):
            f = 0.8 * max(w, h)
    M = np.diag([1 / f, 1 / f, 1]) @ H
    lam = (np.linalg.norm(M[:, 0]) + np.linalg.norm(M[:, 1])) / 2
    r1, r2, t = M[:, 0] / lam, M[:, 1] / lam, M[:, 2] / lam
    if t[2] < 0:
        r1, r2, t = -r1, -r2, -t
    R = np.c_[r1, r2, np.cross(r1, r2)]
    rel = -R.T @ t - [4, 4, 0]
    return float(np.degrees(np.arctan2(abs(rel[2]), np.hypot(rel[0], rel[1])))), float(np.degrees(np.arctan2(rel[0], -rel[1])) % 360)
