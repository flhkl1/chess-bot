"""Overhead / diagonal camera poses that adapt to the layout (board size, border, arm). Same viewing geometry as the real rig's
overhead camera (oblique, ~66 deg elevation, looking along the board's files from the robot side, 116 mm to the side), with the
distance solved so that the WHOLE board including its border is inside the frame with a margin. If the camera agent's
`src/pieces/camera/overhead_pose.py` is present it is used instead (see `overhead_pose`)."""
from __future__ import annotations

import numpy as np

AIM = 45.5      # vertical field of view of the overhead camera (deg), as before


def _project_corners(eye, look, fovy, aspect, pts):
    z = eye - look
    z = z / np.linalg.norm(z)
    x = np.cross([0, 0, 1], z)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    pc = (pts - eye) @ np.stack([x, y, z], 1)
    f = 1.0 / np.tan(np.deg2rad(fovy) / 2)
    u = f * pc[:, 0] / -pc[:, 2] / aspect
    v = f * pc[:, 1] / -pc[:, 2]
    return u, v, -pc[:, 2]


def board_corners(L, with_pieces=True):
    h = 4 * L.square + L.border
    c = np.asarray(L.center, float)
    top = L.board_top
    tall = 0.075 * L.piece_scale if with_pieces else 0.0       # include the piece heights so tall pieces stay in frame
    return np.array([[c[0] + sx * h, c[1] + sy * h, z] for sx in (-1, 1) for sy in (-1, 1) for z in (top, top + tall)])


def overhead_pose(L, arm="short", fovy=AIM, aspect=16 / 9, elev_deg=66.0, lateral=0.116, margin=0.93):
    """-> (eye, look, fovy) in the world frame. Uses the camera agent's `overhead_pose()` (src/pieces/camera/overhead_pose.py:
    whole board + border in frame with >= 5 % margin, >= 40 px per square, arm keep-out) when it is importable; otherwise the
    local fit (same viewing geometry, distance solved from the board corners)."""
    try:
        import sys
        from pathlib import Path
        sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src" / "pieces" / "camera"))
        from overhead_pose import overhead_pose as op_pose
        from .scene import arm_name
        bm = L.to_board_model(0)                    # robot-0 frame is the arm origin; the module wants the pan axis as origin (38.8 mm ahead)
        for k in ("corners_mm",):
            bm[k] = {n: [p[0], p[1] - 38.8, p[2]] for n, p in bm[k].items()}
        bm["center_mm"] = [bm["center_mm"][0], bm["center_mm"][1] - 38.8, bm["center_mm"][2]]
        nm = arm_name(arm)
        out = op_pose(bm, arm={"stock": "short"}.get(nm, nm if nm in ("extended", "long") else "short"), base_xy=(0.0, 0.0))
        c0 = np.array([L.center[0], L.center[1], L.board_top])
        eye = c0 + np.array(out["eye_rel_board_centre_mm"]) / 1000.0
        look = c0 + np.array(out["look_rel_board_centre_mm"]) / 1000.0
        return eye, look, float(out["fovy_deg"])
    except Exception as e:                           # noqa: BLE001
        import warnings
        warnings.warn(f"overhead_pose module unavailable ({e}); using the local fit")
    c = np.array([L.center[0], L.center[1], L.board_top])
    el = np.deg2rad(elev_deg)
    dirv = np.array([0.0, np.cos(el), -np.sin(el)])
    pts = board_corners(L)
    eye = c - dirv * 2.5 + np.array([lateral, 0.0, 0.0])
    for d in np.linspace(0.25, 2.5, 200):
        e = c - dirv * d + np.array([lateral, 0.0, 0.0])
        u, v, depth = _project_corners(e, e + dirv, fovy, aspect, pts)
        if depth.min() > 0.05 and np.abs(u).max() <= margin and np.abs(v).max() <= margin:
            eye = e
            break
    look = c.copy()
    look[0] = eye[0]
    return eye, look, fovy


def diag_pose(L, fovy=45.0, margin=0.93, aspect=16 / 9):
    """Diagonal camera: from the +x side, behind the near edge, looking across the board; distance fitted to the board."""
    c = np.array([L.center[0], L.center[1], L.board_top])
    pts = board_corners(L)
    dirh = np.array([-0.96, 0.28, 0.0])
    dirh /= np.linalg.norm(dirh)
    for d in np.linspace(0.3, 3.0, 200):
        eye = c - dirh * d + np.array([0, 0, 0.45 * d])
        look = c + np.array([0.0, 0.0, 0.0])
        u, v, depth = _project_corners(eye, look, fovy, aspect, pts)
        if depth.min() > 0.05 and np.abs(u).max() <= margin and np.abs(v).max() <= margin:
            return eye, look, fovy
    return c - dirh * 3.0 + np.array([0, 0, 1.2]), c, fovy
