"""Pieces standing on the TABLE beside the board, found by a fixed camera against a photo of the empty table (2026-12-03, long arm: the pieces
to set the board up from, and later the captured ones).

The YOLO piece detector finds nothing on this rig (0 boxes on the overhead, side and wrist views of 32 pieces under the evening light), so this is
plain background subtraction: |frame - empty table| in Lab, the board slab and the arm masked out, piece-sized blobs kept. Each blob is then fitted
with the calibrated camera model (calib/extrinsics_long.json; frames undistorted, K = newK) as an upright solid of revolution: the blob's lowest
point is the near edge of the base circle on the table and its left / right edges are the widest silhouette, which fixes (x, y); the top edge gives
the height, which with the colour (blob brightness) narrows the type (measured profiles: pawn 28, rook 33, bishop 36, knight 40, queen 50,
king 53 mm). A wrist-camera look before every grasp (Session.hover_piece on the table plane) refines the position further.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import cv2
import numpy as np


@dataclass
class TablePiece:
    xy: np.ndarray                    # m, arm frame: centre of the base on the table
    height_m: float                   # fitted height above the table
    white: bool
    area_px: int
    box: tuple                        # (u0, v0, u1, v1) blob box in the frame
    types: list = field(default_factory=list)     # candidate types, nearest height first

    def as_dict(self):
        return dict(xy_mm=[round(float(v) * 1000, 1) for v in self.xy], height_mm=round(self.height_m * 1000, 1), white=self.white,
                    area_px=self.area_px, box=[int(v) for v in self.box], types=self.types)


def slab_mask(cam, L, shape, z, margin=0.004):
    """True over the board slab (playing area + border + margin) and everything above it up to the tallest piece, as seen by `cam`."""
    half = 4 * L.square + L.border + L.hinge_gap / 2 + margin
    th = np.deg2rad(L.yaw_deg)
    R = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
    pts = []
    for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
        xy = np.asarray(L.center) + R @ np.array([sx * half, sy * half])
        for dz in (0.0, 0.06):
            pts.append([xy[0] * 1000, xy[1] * 1000, (z + dz) * 1000])
    uv = cam.project(np.array(pts))
    m = np.zeros(shape[:2], np.uint8)
    cv2.fillConvexPoly(m, cv2.convexHull(uv.astype(np.float32)).astype(np.int32), 1)
    return m.astype(bool)


def foreground(frame_bgr, empty_bgr, thr=22.0):
    """|frame - empty| in Lab (L weighted down: the lamp's flicker and auto exposure move brightness more than colour)."""
    a = cv2.cvtColor(cv2.GaussianBlur(frame_bgr, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32)
    b = cv2.cvtColor(cv2.GaussianBlur(empty_bgr, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32)
    d = a - b
    d[..., 0] -= np.median(d[..., 0])                 # global brightness change
    dist = np.sqrt((0.6 * d[..., 0]) ** 2 + d[..., 1] ** 2 + d[..., 2] ** 2)
    fg = (dist > thr).astype(np.uint8)
    fg = cv2.morphologyEx(fg, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    fg = cv2.morphologyEx(fg, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    return fg.astype(bool), dist


def fit_piece(cam, box, z_table, r_base=0.0115, iters=30):
    """(x, y) m of an upright piece whose silhouette has the box (u0, v0, u1, v1), and its height: Gauss-Newton on the projected base circle's
    lowest point and horizontal middle; then the height whose projected top meets v0."""
    u0, v0, u1, v1 = box
    target = np.array([(u0 + u1) / 2.0, float(v1)])
    ang = np.linspace(0, 2 * np.pi, 36, endpoint=False)
    circ = np.c_[np.cos(ang), np.sin(ang)] * r_base

    def base_pt(xy):
        P = np.c_[(xy + circ) * 1000.0, np.full(len(circ), z_table * 1000.0)]
        uv = cam.project(P)
        k = int(np.argmax(uv[:, 1]))
        return np.array([uv[:, 0].mean(), uv[k, 1]])

    d = cam.rays(np.array([target]))[0]
    c = cam.center
    t = (z_table * 1000.0 - c[2]) / d[2]
    xy = (c + t * d)[:2] / 1000.0
    for _ in range(iters):
        f = base_pt(xy) - target
        if np.abs(f).max() < 0.05:
            break
        J = np.zeros((2, 2))
        for k in range(2):
            e = np.zeros(2)
            e[k] = 1e-4
            J[:, k] = (base_pt(xy + e) - base_pt(xy)) / 1e-4
        xy = xy - np.linalg.lstsq(J, f, rcond=None)[0]
    # height: the top of the silhouette (v0) is the far edge of the piece's top
    best_h, best_e = 0.03, 1e9
    for h in np.arange(0.015, 0.07, 0.0005):
        P = np.c_[(xy + circ * 0.6) * 1000.0, np.full(len(circ), (z_table + h) * 1000.0)]
        e = abs(cam.project(P)[:, 1].min() - v0)
        if e < best_e:
            best_h, best_e = float(h), e
    return xy, best_h


HEIGHTS = {"pawn": 0.028, "rook": 0.033, "bishop": 0.036, "knight": 0.040, "queen": 0.050, "king": 0.053}


def find(frame_bgr, empty_bgr, cam, L, z_table, exclude=None, min_area=120, max_area=6000, heights=None):
    """-> [TablePiece], sorted by x. `exclude`: extra bool mask of pixels to ignore (the arm)."""
    heights = heights or HEIGHTS
    fg, _ = foreground(frame_bgr, empty_bgr)
    fg &= ~slab_mask(cam, L, fg.shape, L.board_top)
    if exclude is not None:
        fg &= ~exclude
    n, lbl, stats, cent = cv2.connectedComponentsWithStats(fg.astype(np.uint8))
    gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
    bg = cv2.cvtColor(empty_bgr, cv2.COLOR_BGR2GRAY)
    out = []
    for k in range(1, n):
        x, y, w, h, a = stats[k]
        if not (min_area <= a <= max_area) or h < 12 or w < 8:
            continue
        m = lbl == k
        white = float(np.median(gray[m])) > float(np.median(bg[m])) + 25
        xy, hh = fit_piece(cam, (x, y, x + w - 1, y + h - 1), z_table)
        types = sorted(heights, key=lambda t: abs(heights[t] - hh))
        out.append(TablePiece(xy, hh, white, int(a), (int(x), int(y), int(x + w - 1), int(y + h - 1)), types[:3]))
    return sorted(out, key=lambda p: (p.xy[0], p.xy[1]))


def overlay(frame_bgr, pieces, cam, z_table, path):
    vis = frame_bgr.copy()
    for i, p in enumerate(pieces):
        u0, v0, u1, v1 = p.box
        col = (255, 255, 255) if p.white else (0, 0, 255)
        cv2.rectangle(vis, (u0, v0), (u1, v1), col, 1)
        q = cam.project(np.array([[p.xy[0] * 1000, p.xy[1] * 1000, z_table * 1000]]))[0]
        cv2.drawMarker(vis, (int(q[0]), int(q[1])), (0, 255, 0), cv2.MARKER_CROSS, 8, 1)
        cv2.putText(vis, f"{i}:{p.types[0][0]}{p.height_m * 1000:.0f}", (u0, v0 - 3), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 255, 255), 1)
    cv2.imwrite(str(path), vis)
