"""Wrist-camera refinement of where a piece really stands (grasp) and how the board lattice sits under the
gripper (placement check).

Needs the hand-eye calibration (real.handeye, saved as calib/wrist_hand_eye.json) and the TWIN's FK (the extended
arm), and an UNDISTORTED wrist frame with its pinhole K. The arm hovers (closed jaw, `plan_hover`) above a square
at the hover height, the frame is grabbed, and:
  * `locate_piece`: the square's own colour is the median of its four footprint corners (round pieces leave them
    free); pixels deviating from it inside the footprint are the piece; the silhouette centroid is intersected
    with the plane at half the piece height. Returns the base-frame (x, y), or None if it is not trustworthy.
  * Rejections (-> fall back to the board-model square centre): too few / too many piece pixels, offset larger than
    0.4 square, hand-eye missing. A white piece on a light square can have low contrast: then it is rejected, not guessed.
This is a classical first version; its accuracy on the real arm is MEASURED in the test ladder (step 6 of REAL_ROBOT.md)."""
from __future__ import annotations

import numpy as np

from . import handeye as H


def camera_pose_base(kin, q5, T_gripper_cam) -> np.ndarray:
    return H.gripper_pose(kin, q5) @ np.asarray(T_gripper_cam, float)


def project_points(T_base_cam, K, pts_base):
    Tcb = np.linalg.inv(T_base_cam)
    pc = (Tcb[:3, :3] @ np.atleast_2d(pts_base).T).T + Tcb[:3, 3]
    uv = (K @ pc.T).T
    return uv[:, :2] / uv[:, 2:3], pc[:, 2]


def unproject_to_z(T_base_cam, K, uv, z):
    ray = np.linalg.inv(K) @ np.array([uv[0], uv[1], 1.0])
    d = T_base_cam[:3, :3] @ ray
    o = T_base_cam[:3, 3]
    return o + d * ((z - o[2]) / d[2])


def locate_piece(image_rgb, T_base_cam, K, square_xy, square_m, board_top, piece_h, thr=28.0,
                 min_frac=0.06, max_frac=0.7, max_offset=0.4):
    """-> (xy or None, info dict)."""
    import cv2
    h, w = image_rgb.shape[:2]
    c = np.array([square_xy[0], square_xy[1], board_top])
    half = 0.5 * square_m
    corners = np.array([c + [sx * half * 0.92, sy * half * 0.92, 0] for sx in (-1, 1) for sy in (-1, 1)])
    cuv, cz = project_points(T_base_cam, K, corners)
    if (cz <= 0).any() or (cuv < 0).any() or (cuv[:, 0] >= w).any() or (cuv[:, 1] >= h).any():
        return None, {"why": "square not fully in view"}
    lab = cv2.cvtColor(image_rgb, cv2.COLOR_RGB2LAB).astype(np.float32)
    patch = []
    for p in cuv:
        x, y = int(p[0]), int(p[1])
        patch.append(np.median(lab[max(0, y - 3):y + 4, max(0, x - 3):x + 4].reshape(-1, 3), axis=0))
    bg = np.median(np.array(patch), axis=0)
    # footprint of the square widened upward by the piece height, as a convex hull
    pts = np.array([c + [sx * half, sy * half, dz] for sx in (-1, 1) for sy in (-1, 1) for dz in (0.0, piece_h)])
    huv, _ = project_points(T_base_cam, K, pts)
    mask = np.zeros((h, w), np.uint8)
    cv2.fillConvexPoly(mask, cv2.convexHull(huv.astype(np.float32)).astype(np.int32), 1)
    diff = np.linalg.norm(lab - bg, axis=2)
    fg = (diff > thr) & mask.astype(bool)
    fg = cv2.morphologyEx(fg.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    frac = fg.sum() / max(mask.sum(), 1)
    info = {"fg_frac": float(frac)}
    if not (min_frac <= frac <= max_frac):
        return None, {**info, "why": f"foreground fraction {frac:.2f} outside [{min_frac}, {max_frac}]"}
    n, lbl, stats, cent = cv2.connectedComponentsWithStats(fg)
    k = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    xy = unproject_to_z(T_base_cam, K, cent[k], board_top + 0.5 * piece_h)[:2]
    off = float(np.linalg.norm(xy - np.asarray(square_xy)))
    info["offset_mm"] = off * 1000
    if off > max_offset * square_m:
        return None, {**info, "why": f"offset {off*1000:.1f} mm > {max_offset} square"}
    return xy, info


def look_occupancy(image_rgb, T_base_cam, K, square_xy, square_m, board_top, piece_h, empty_frac=0.03, occupied_frac=0.08):
    """Wrist look at ONE square -> True (a piece stands there) / False (empty) / None (cannot tell). Uses the same
    background-vs-foreground test as `locate_piece`; it measures occupancy only, not the piece type."""
    xy, info = locate_piece(image_rgb, T_base_cam, K, square_xy, square_m, board_top, piece_h, min_frac=0.0, max_frac=1.0,
                            max_offset=10.0)
    if "fg_frac" not in info:
        return None
    f = info["fg_frac"]
    return True if f >= occupied_frac else (False if f <= empty_frac else None)
