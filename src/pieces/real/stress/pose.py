"""Camera nadir in canvas coordinates, from the board homography and the focal length (T3 'upright' crop).
A tall piece leans, in the rectified canvas, along the ray from the point on the board under the camera (nadir) through the piece's base; the 'upright' crop is
rotated per square to that direction. Pose: K^-1 H = lambda [r1 r2 t] (board units = squares), camera centre C = -R^T t, nadir = (Cx, Cy)."""
import cv2
import numpy as np

OUTER = np.array([[0, 0], [8, 0], [8, 8], [0, 8]], np.float32)


def nadir_canvas(corners, K, quad):
    """corners: a1,h1,h8,a8 px (image the canvas was cut from); K: 3x3; quad: canvas quad [TL,TR,BR,BL] px. Returns (nadir_x, nadir_y in canvas px, camera elevation in degrees) as float32 (3,); the elevation is that of the camera above the board centre (same solve as focal_elev)."""
    from data import CANVAS_QUAD

    H = cv2.getPerspectiveTransform(OUTER, np.asarray(corners, np.float32))
    M = np.linalg.inv(K) @ H
    lam = 1.0 / np.linalg.norm(M[:, 0])
    if M[2, 2] * lam < 0:
        lam = -lam
    r1, r2, t = M[:, 0] * lam, M[:, 1] * lam, M[:, 2] * lam
    r3 = np.cross(r1, r2)
    R = np.stack([r1, r2, r3], 1)
    C = -R.T @ t
    p = H @ np.array([C[0], C[1], 1.0])
    img_pt = p[:2] / p[2]
    Hq = cv2.getPerspectiveTransform(CANVAS_QUAD, np.asarray(quad, np.float32))  # canvas -> image
    q = np.linalg.inv(Hq) @ np.array([img_pt[0], img_pt[1], 1.0])
    elev = np.degrees(np.arctan2(abs(C[2]), np.hypot(C[0] - 4, C[1] - 4)))
    return np.array([q[0] / q[2], q[1] / q[2], elev], np.float32)


def focal_elev(corners, W, H, f_fallback=None):
    """Focal length (px) and camera elevation (deg) from the 4 corners (a1,h1,h8,a8) alone; same solve as real/angles_validate.estimate (principal point = image centre);
    f_fallback (default max(W,H)) is used when the two-constraint solve is outside 0.7-1.4x of it."""
    f_fb = f_fallback or float(max(W, H))
    c = np.asarray(corners, np.float64) - [W / 2, H / 2]
    Hm = cv2.getPerspectiveTransform(OUTER, c.astype(np.float32)).astype(np.float64)
    Hm = Hm / np.linalg.norm(Hm[:, 0])
    h1, h2 = Hm[:, 0], Hm[:, 1]
    f2 = []
    den = h1[2] * h2[2]
    if abs(den) > 1e-12:
        f2.append(-(h1[0] * h2[0] + h1[1] * h2[1]) / den)
    den = h1[2] ** 2 - h2[2] ** 2
    if abs(den) > 1e-12:
        f2.append(-(h1[0] ** 2 + h1[1] ** 2 - h2[0] ** 2 - h2[1] ** 2) / den)
    f2 = [x for x in f2 if x > 0]
    f_img = np.sqrt(np.median(f2)) if f2 else np.nan
    f = f_img if np.isfinite(f_img) and 0.7 * f_fb < f_img < 1.4 * f_fb else f_fb
    M = np.diag([1 / f, 1 / f, 1]) @ Hm
    lam = (np.linalg.norm(M[:, 0]) + np.linalg.norm(M[:, 1])) / 2
    r1, r2, t = M[:, 0] / lam, M[:, 1] / lam, M[:, 2] / lam
    if t[2] < 0:
        r1, r2, t = -r1, -r2, -t
    R = np.c_[r1, r2, np.cross(r1, r2)]
    rel = -R.T @ t - [4, 4, 0]
    return float(f), float(np.degrees(np.arctan2(abs(rel[2]), np.hypot(rel[0], rel[1]))))
