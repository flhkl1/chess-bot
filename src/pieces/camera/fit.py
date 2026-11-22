"""Place a camera at (elevation, azimuth) about the board centre, at the smallest distance that keeps the board prism in frame."""
import numpy as np

from geom import BORDER_MM, BOARD_CY, BOARD_TOP, CELL, F, H, K, W, Cam, uv_to_world

CENTRE = np.array([0.0, BOARD_CY, BOARD_TOP])


def dir_from(elev, az):
    e, a = np.radians(elev), np.radians(az)
    return np.array([-np.sin(a) * np.cos(e), np.cos(a) * np.cos(e), np.sin(e)])   # see geom.py: az 0 = White side (+y)


def prism(top_mm=63.0):
    b = BORDER_MM / CELL
    uv = np.array([[-b, -b], [8 + b, -b], [8 + b, 8 + b], [-b, 8 + b], [4, -b], [4, 8 + b], [-b, 4], [8 + b, 4]], float)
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


def rect_inside(cam, top_mm=63.0, corner_margin=0.02, top_clip=0.03):
    """The RECTIFIED 74.9 deg pinhole image (what the policy and the vision code use): board surface corners at least
    corner_margin inside the frame, piece tops (board prism at king height) clipped by at most top_clip of the frame."""
    b = BORDER_MM / CELL
    uv = np.array([[-b, -b], [8 + b, -b], [8 + b, 8 + b], [-b, 8 + b]], float)   # outer edge of the border
    p, z = cam.proj(uv_to_world(uv[:, 0], uv[:, 1], BOARD_TOP))
    q, zq = cam.proj(prism(top_mm))
    if (z < 20).any() or (zq < 20).any():
        return False
    m = corner_margin
    ok1 = (p[:, 0] > m * W).all() and (p[:, 0] < (1 - m) * W).all() and (p[:, 1] > m * H).all() and (p[:, 1] < (1 - m) * H).all()
    ok2 = (q[:, 0] > -top_clip * W).all() and (q[:, 0] < (1 + top_clip) * W).all() and (q[:, 1] > -top_clip * H).all() and (q[:, 1] < (1 + top_clip) * H).all()
    return bool(ok1 and ok2)


def place_rect(elev, az, top_mm=63.0, corner_margin=0.02, top_clip=0.0, scale=1.0):
    """Like place(), but fitted in the rectified pinhole image and re-aimed (aim point moved up/down the board-centre
    vertical) to the aim that allows the smallest distance. Returns (cam, dist, aim_dz) or None."""
    d_ = dir_from(elev, az)
    best = None
    for dz in np.arange(-160.0, 161.0, 10.0):
        aim = CENTRE + [0, 0, dz]
        if not rect_inside(Cam(CENTRE + 3000 * d_, aim), top_mm, corner_margin, top_clip):
            continue
        lo, hi = 50.0, 3000.0
        for _ in range(40):
            mid = (lo + hi) / 2
            if rect_inside(Cam(CENTRE + mid * d_, aim), top_mm, corner_margin, top_clip):
                hi = mid
            else:
                lo = mid
        if best is None or hi < best[0]:
            best = (hi, dz)
    if best is None:
        return None
    hi, dz = best
    hi *= scale   # scale > 1 stands farther back along the same line (more arm clearance, fewer pixels)
    return Cam(CENTRE + hi * d_, CENTRE + [0, 0, dz]), hi, dz
