"""Board-frame conventions shared by the whole project.

Board frame (2D, units = squares): origin at the outer corner of a1, +x along files a->h,
+y along ranks 1->8. The playing area spans [0,8] x [0,8]. Square (f, r) with f, r in 0..7
spans [f, f+1] x [r, r+1]; it is dark iff (f + r) % 2 == 0 (a1 is dark).

Outer corners, always in this order: a1, h1, h8, a8 -> (0,0), (8,0), (8,8), (0,8).
A homography H maps board coords (squares) -> image pixels.
"""

import cv2
import numpy as np

OUTER = np.array([[0, 0], [8, 0], [8, 8], [0, 8]], np.float64)
INNER = np.array([[i, j] for j in range(1, 8) for i in range(1, 8)], np.float64)  # 49 inner X-corners
FILES = "abcdefgh"
SQUARE_NAMES = [f"{FILES[f]}{r + 1}" for r in range(8) for f in range(8)]  # index = r*8 + f


def apply_h(H, pts):
    pts = np.asarray(pts, np.float64).reshape(-1, 1, 2)
    return cv2.perspectiveTransform(pts, H).reshape(-1, 2)


def h_from_corners(corners_img):
    """Board->image homography from the 4 outer corners (a1, h1, h8, a8 order)."""
    return cv2.getPerspectiveTransform(OUTER.astype(np.float32), np.asarray(corners_img, np.float32))


def corners_from_h(H):
    return apply_h(H, OUTER)


def rotate_corner_order(corners, k):
    """Cyclic shift: the board seen rotated by k*90 deg in the board labelling."""
    return np.roll(np.asarray(corners), -k, axis=0)


def resolve_180(corners, ref_corners=None, image_shape=None):
    """Chess-pattern parity fixes 90-degree ambiguity but not 180 (a1 and h8 are both dark).
    Pick between `corners` and its 180-rotated version using a reference (e.g. last known pose),
    else assume White's side (rank 1) is the side nearer the image bottom."""
    c0 = np.asarray(corners, np.float64)
    c1 = rotate_corner_order(c0, 2)
    if ref_corners is not None:
        ref = np.asarray(ref_corners, np.float64)
        return c0 if np.linalg.norm(c0 - ref) <= np.linalg.norm(c1 - ref) else c1
    # rank-1 edge = corners 0,1. Larger mean y = nearer image bottom.
    return c0 if c0[:2, 1].mean() >= c1[:2, 1].mean() else c1
