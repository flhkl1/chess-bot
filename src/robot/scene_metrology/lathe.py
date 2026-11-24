"""Silhouette of a turned (lathe) piece under a pinhole camera, rasterised with anti-aliasing.

A piece is (cx, cy, z0, zs[n], rs[n]): axis at (cx, cy), base on the plane z0, radius rs[i] at height zs[i] above the base.
Silhouette = union over consecutive nodes of the convex hull of the two projected rings (= the exact silhouette of a frustum)."""
from __future__ import annotations

import cv2
cv2.setNumThreads(1)
import numpy as np

M_RING = 20
_ANG = np.linspace(0, 2 * np.pi, M_RING, endpoint=False)
_UNIT = np.stack([np.cos(_ANG), np.sin(_ANG)], 1)
SH = 4                                        # sub-pixel bits of cv2.fillConvexPoly


class FastCam:
    """Undistorted pinhole camera from board_geometry.Camera (pixel centres at integer coordinates, OpenCV convention)."""

    def __init__(self, cam, size):
        self.name = cam.name
        self.R = np.asarray(cam.T_rc[:3, :3], float)
        self.t = np.asarray(cam.T_rc[:3, 3], float)
        self.fx, self.fy = float(cam.K[0, 0]), float(cam.K[1, 1])
        self.cx, self.cy = float(cam.K[0, 2]), float(cam.K[1, 2])
        self.size = size                      # (W, H)

    def project(self, X):
        Xc = (np.asarray(X, float) - self.t) @ self.R
        z = Xc[..., 2]
        return np.stack([self.fx * Xc[..., 0] / z + self.cx, self.fy * Xc[..., 1] / z + self.cy], -1), z

    def ray_dir(self, uv):
        d = np.array([(uv[0] - self.cx) / self.fx, (uv[1] - self.cy) / self.fy, 1.0])
        d = self.R @ d
        return d / np.linalg.norm(d)

    @property
    def centre(self):
        return self.t

    def elevation_deg(self, X):
        """Angle (deg) of the viewing ray to X above the horizontal plane."""
        d = np.asarray(X, float) - self.t
        return float(np.degrees(np.arctan2(-d[2], np.hypot(d[0], d[1]))))


def ring_points(cx, cy, z0, zs, rs):
    zs, rs = np.asarray(zs, float), np.asarray(rs, float)
    P = np.empty((len(zs), M_RING, 3))
    P[:, :, 0] = cx + rs[:, None] * _UNIT[None, :, 0]
    P[:, :, 1] = cy + rs[:, None] * _UNIT[None, :, 1]
    P[:, :, 2] = z0 + zs[:, None]
    return P


def draw_piece(canvas, cam: FastCam, cx, cy, z0, zs, rs, value=255):
    """Draw the anti-aliased silhouette of one lathe piece into `canvas` (uint8, HxW)."""
    P = ring_points(cx, cy, z0, zs, rs)
    px, z = cam.project(P)
    if (z <= 1.0).any():
        return False
    q = np.round(px * (1 << SH)).astype(np.int32)
    for i in range(len(zs) - 1):
        hull = cv2.convexHull(np.concatenate([q[i], q[i + 1]], 0))
        cv2.fillConvexPoly(canvas, hull, value, lineType=cv2.LINE_AA, shift=SH)
    return True


def piece_bbox(cam: FastCam, cx, cy, z0, h, r, pad=6):
    """Pixel bounding box (x0, y0, x1, y1) of a cylinder of height h and radius r (generous envelope)."""
    zs = [0.0, h]
    P = ring_points(cx, cy, z0, zs, [r, r])
    px, z = cam.project(P.reshape(-1, 3))
    W, H = cam.size
    x0, y0 = np.floor(px.min(0)).astype(int) - pad
    x1, y1 = np.ceil(px.max(0)).astype(int) + pad
    return max(x0, 0), max(y0, 0), min(x1, W), min(y1, H)


def draw_head(canvas, cam: FastCam, cx, cy, z0, phi, length, half_width, za, zb, value=255):
    """Knight head: a box from the axis out to `length` along the heading phi (rad), half-width `half_width`, between heights za and zb."""
    c, s = np.cos(phi), np.sin(phi)
    pts = []
    for lx in (0.0, length):
        for ly in (-half_width, half_width):
            for z in (za, zb):
                pts.append([cx + c * lx - s * ly, cy + s * lx + c * ly, z0 + z])
    px, z = cam.project(np.array(pts))
    if (z <= 1.0).any():
        return False
    hull = cv2.convexHull(np.round(px * (1 << SH)).astype(np.int32))
    cv2.fillConvexPoly(canvas, hull, value, lineType=cv2.LINE_AA, shift=SH)
    return True
