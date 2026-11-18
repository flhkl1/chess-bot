"""Place a camera at (elevation, azimuth) about the board centre, at the smallest distance that keeps the board prism in frame."""
import numpy as np

from geom import BOARD_CY, BOARD_TOP, F, H, K, W, Cam, uv_to_world

CENTRE = np.array([0.0, BOARD_CY, BOARD_TOP])


def dir_from(elev, az):
    e, a = np.radians(elev), np.radians(az)
    return np.array([-np.sin(a) * np.cos(e), np.cos(a) * np.cos(e), np.sin(e)])   # see geom.py: az 0 = White side (+y)


def prism(top_mm=63.0):
    uv = np.array([[0, 0], [8, 0], [8, 8], [0, 8], [4, 0], [4, 8], [0, 4], [8, 4]], float)
    lo = uv_to_world(uv[:, 0], uv[:, 1], BOARD_TOP)
    hi = uv_to_world(uv[:, 0], uv[:, 1], BOARD_TOP + top_mm)
    return np.vstack([lo, hi])


def in_frame(cam, pts, margin=0.04):
    p, z = cam.proj_distorted(pts)
    if (z <= 20).any():
        return False
    return bool((p[:, 0] > margin * W).all() and (p[:, 0] < (1 - margin) * W).all()
                and (p[:, 1] > margin * H).all() and (p[:, 1] < (1 - margin) * H).all())


def place(elev, az, top_mm=63.0, margin=0.04, dist=None, aim=CENTRE):
    """Camera at elevation/azimuth (pose() convention) aimed at `aim`. dist=None -> smallest distance that fits."""
    d_ = dir_from(elev, az)
    pts = prism(top_mm)
    if dist is None:
        lo, hi = 50.0, 3000.0
        if not in_frame(Cam(aim + hi * d_, aim), pts, margin):
            return None
        for _ in range(40):
            mid = (lo + hi) / 2
            if in_frame(Cam(aim + mid * d_, aim), pts, margin):
                hi = mid
            else:
                lo = mid
        dist = hi
    cam = Cam(aim + dist * d_, aim)
    return cam, dist, in_frame(cam, pts, margin)
