"""Camera nadir in canvas coordinates, from the board homography and the focal length (T3 'upright' crop).
A tall piece leans, in the rectified canvas, along the ray from the point on the board under the camera (nadir) through the piece's base; the 'upright' crop is
rotated per square to that direction. Pose: K^-1 H = lambda [r1 r2 t] (board units = squares), camera centre C = -R^T t, nadir = (Cx, Cy)."""
import cv2
import numpy as np

OUTER = np.array([[0, 0], [8, 0], [8, 8], [0, 8]], np.float32)


def nadir_canvas(corners, K, quad):
    """corners: a1,h1,h8,a8 px (image the canvas was cut from); K: 3x3; quad: canvas quad [TL,TR,BR,BL] px. Returns nadir (2,) in canvas px (float32)."""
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
    return (q[:2] / q[2]).astype(np.float32)
