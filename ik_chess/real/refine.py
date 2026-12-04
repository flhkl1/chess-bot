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


def locate_piece_colour(image_rgb, T_base_cam, K, xy_guess, plane_z, piece_h, white, radius_m=0.03, min_px=120, max_px=60000, piece_r=None):
    """A piece on a varied background (the table beside the board: wood, grey mat, black tape), 2026-12-03: `locate_piece` takes its background
    colour from the corners of a square-sized window, which on the table land on different materials (successive looks at the bishop jumped
    6-9 mm). Here the piece's OWN colour decides: the brightest low-saturation pixels for white, the darkest for black, inside a disc of
    `radius_m` around the guess (projected from the table up to the piece's top), the gripper's region masked out; the piece-coloured blob
    nearest to where the guess projects, its centroid unprojected at mid-height. -> (xy or None, info)."""
    import cv2
    from .wrist_board import gripper_mask
    h, w = image_rgb.shape[:2]
    ang = np.linspace(0, 2 * np.pi, 24, endpoint=False)
    pts = np.array([[xy_guess[0] + radius_m * np.cos(a), xy_guess[1] + radius_m * np.sin(a), plane_z + z] for a in ang for z in (0.0, piece_h)])
    uv, zc = project_points(T_base_cam, K, pts)
    if (zc <= 0).any():
        return None, {"why": "window behind the camera"}
    win = np.zeros((h, w), np.uint8)
    cv2.fillConvexPoly(win, cv2.convexHull(uv.astype(np.float32)).astype(np.int32), 1)
    inside = win.astype(bool) & gripper_mask(h, w)
    if inside.sum() < 500:
        return None, {"why": "window out of view"}
    lab = cv2.cvtColor(image_rgb, cv2.COLOR_RGB2LAB)
    L = lab[..., 0].astype(np.float32)
    chroma = np.hypot(lab[..., 1].astype(np.float32) - 128.0, lab[..., 2].astype(np.float32) - 128.0)
    if white:
        thr = max(150.0, float(np.percentile(L[inside], 85)) - 10.0)
        fg = (L > thr) & (chroma < 40.0)
    else:
        thr = min(40.0, float(np.percentile(L[inside], 12)) + 8.0)    # black pieces L 11-21 in the evening light, the black tape 25-33, the arm's shadow 40-52 (run 013555): 55 took the shadow; the tape is left to the size and edge checks
        fg = L < thr
    fg = (fg & inside).astype(np.uint8)
    fg = cv2.morphologyEx(fg, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    fg = cv2.morphologyEx(fg, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    n, lbl, stats, cent = cv2.connectedComponentsWithStats(fg)
    c_uv, _ = project_points(T_base_cam, K, np.array([[xy_guess[0], xy_guess[1], plane_z + 0.5 * piece_h]]))
    best, info = None, {"thr": round(thr, 1), "blobs": int(n - 1)}
    # 2026-12-04 (run 013555, a black pawn among the R group): the darkest blob in the window was the black TAPE on the table; three looks
    # walked the jaw onto it and the grasp closed on nothing. A piece's blob is about the size of its projected silhouette and lies inside
    # the window; tape runs out of it.
    band = None
    if piece_r is not None:
        sil = np.array([[xy_guess[0] + piece_r * np.cos(a), xy_guess[1] + piece_r * np.sin(a), plane_z + z] for a in ang for z in (0.0, piece_h)])
        su, _ = project_points(T_base_cam, K, sil)
        a_exp = float(cv2.contourArea(cv2.convexHull(su.astype(np.float32))))
        min_px, max_px = max(min_px, int(0.15 * a_exp)), min(max_px, int(2.5 * a_exp))     # a shiny black piece keeps only its dark core: well under its silhouette
        info["area_exp_px"] = int(a_exp)
        band = inside & ~cv2.erode(inside.astype(np.uint8), np.ones((9, 9), np.uint8)).astype(bool)
    for k in range(1, n):
        a = int(stats[k, cv2.CC_STAT_AREA])
        if not (min_px <= a <= max_px):
            continue
        if band is not None and int(np.count_nonzero(band & (lbl == k))) > 40:
            continue                                   # cut by the window's edge: something larger than a piece (tape, a crowd)
        d = float(np.linalg.norm(cent[k] - c_uv[0]))
        if best is None or d < best[0]:
            best = (d, k, a)
    if best is None:
        return None, {**info, "why": "no piece-coloured blob of a piece's size in the window"}
    xy = unproject_to_z(T_base_cam, K, cent[best[1]], plane_z + 0.5 * piece_h)[:2]
    off = float(np.linalg.norm(xy - np.asarray(xy_guess[:2], float)))
    info.update(offset_mm=off * 1000, blob_px=best[2], blob_dist_px=round(best[0], 1))
    if off > radius_m:
        return None, {**info, "why": f"offset {off * 1000:.1f} mm beyond the window"}
    return xy, info


FIXED_JAW_PX = ((405, 720), (578, 455), (642, 455), (668, 720))      # the fixed jaw in the long arm's wrist frames (1280 x 720, undistorted); rigid w.r.t. the camera


def piece_offset_relative(image_rgb, T_base_cam, K, xy_plan, plane_z, profile_r_mm, piece_h, white, radius_m=0.02, min_px=150, jaw_px=FIXED_JAW_PX, along=False):
    """Where the piece stands relative to where the plan put it, seen from the GRASP pose (2026-12-03, long arm): the camera rides on the gripper,
    so at the bottom of the descent its view of the piece is in the gripper's own frame and the arm's model error cancels. The piece is seen at
    ~35 deg (the camera sits ~50 mm beside the jaws), so a centroid unprojected at an assumed height is biased; instead the measured profile
    (calib/piece_profiles.json: radius per 5 mm slice) is projected at the planned position and its silhouette centroid is compared with the
    measured blob's (locate_piece_colour's segmentation): the bias is the same in both. -> (dxy m or None, info)."""
    import cv2
    from .wrist_board import gripper_mask
    h, w = image_rgb.shape[:2]
    ang = np.linspace(0, 2 * np.pi, 24, endpoint=False)
    pts = []
    for k, r in enumerate(profile_r_mm):
        for z in (5.0 * k, min(5.0 * k + 5.0, piece_h * 1000.0)):
            pts += [(xy_plan[0] + r / 1000.0 * np.cos(a), xy_plan[1] + r / 1000.0 * np.sin(a), plane_z + z / 1000.0) for a in ang]
    uvp, zc = project_points(T_base_cam, K, np.array(pts))
    if (zc <= 0).any():
        return None, {"why": "piece behind the camera"}
    pred = np.zeros((h, w), np.uint8)
    cv2.fillConvexPoly(pred, cv2.convexHull(uvp.astype(np.float32)).astype(np.int32), 1)
    jaw = np.zeros((h, w), np.uint8)                 # at the grasp the piece stands between the jaws: mask only the fixed jaw (the moving one fails the colour tests)
    cv2.fillConvexPoly(jaw, (np.array(jaw_px, np.float32) * [w / 1280.0, h / 720.0]).astype(np.int32), 1)
    vis_mask = ~jaw.astype(bool)
    if (pred.astype(bool) & vis_mask).sum() < 0.5 * pred.sum():
        return None, {"why": "the piece is mostly behind the jaws in this view"}
    ys, xs = np.nonzero(pred.astype(bool) & vis_mask)
    c_pred = np.array([np.median(xs), np.median(ys)])
    # the measured blob: the piece's colour in a disc around the plan
    wpts = np.array([[xy_plan[0] + radius_m * np.cos(a), xy_plan[1] + radius_m * np.sin(a), plane_z + z] for a in ang for z in (0.0, piece_h)])
    uvw, _ = project_points(T_base_cam, K, wpts)
    win = np.zeros((h, w), np.uint8)
    cv2.fillConvexPoly(win, cv2.convexHull(uvw.astype(np.float32)).astype(np.int32), 1)
    inside = win.astype(bool) & vis_mask
    lab = cv2.cvtColor(image_rgb, cv2.COLOR_RGB2LAB)
    L = lab[..., 0].astype(np.float32)
    chroma = np.hypot(lab[..., 1].astype(np.float32) - 128.0, lab[..., 2].astype(np.float32) - 128.0)
    if white:
        fg = (L > max(150.0, float(np.percentile(L[inside], 85)) - 10.0)) & (chroma < 40.0)
    else:
        fg = L < min(55.0, float(np.percentile(L[inside], 12)) + 8.0)
    fg = (fg & inside).astype(np.uint8)
    fg = cv2.morphologyEx(fg, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    fg = cv2.morphologyEx(fg, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    n, lbl, stats, cent = cv2.connectedComponentsWithStats(fg)
    best = None
    for k in range(1, n):
        a = int(stats[k, cv2.CC_STAT_AREA])
        if a < min_px:
            continue
        ov = int((pred.astype(bool) & (lbl == k)).sum())                 # the blob that overlaps the predicted silhouette most
        if best is None or ov > best[0]:
            best = (ov, k, a)
    if best is None or best[0] == 0:
        return None, {"why": "no piece-coloured blob over the predicted silhouette", "blobs": int(n - 1)}
    m = lbl == best[1]
    ys2, xs2 = np.nonzero(m & vis_mask)
    c_meas = np.array([np.median(xs2), np.median(ys2)])
    # across the jaws (image-horizontal): the median column. Along the pads (image-vertical): NOT the blob's median (the part of the piece near the
    # jaws is in their shadow) but the silhouette's far edge, the far side of the BASE on the table (from the wrist camera a piece's top is the near
    # end, by the jaws, and its base the far end, at the top of the image), measured vs projected (run 225006: the king read beyond the pads)
    top_pred = float(np.min(uvp[:, 1]))
    top_meas = float(np.percentile(ys2, 2))
    # along=False (default): only across the jaws. The along-the-pads reading moved the jaws off two well-placed pieces (the king of run 225006 and
    # the pawn of 230431, whose frame shows it centred between the jaws while the far edge read 37 px off): logged, not applied, until validated
    duv = np.array([c_meas[0] - c_pred[0], (top_meas - top_pred) if along else 0.0])
    # pixels -> metres: the local projection Jacobian near the base (the far edge is read there)
    z_mid = plane_z + 0.15 * piece_h
    J = np.zeros((2, 2))
    base = project_points(T_base_cam, K, np.array([[xy_plan[0], xy_plan[1], z_mid]]))[0][0]
    for j in range(2):
        e = np.zeros(3)
        e[j] = 1e-3
        J[:, j] = (project_points(T_base_cam, K, np.array([[xy_plan[0] + e[0], xy_plan[1] + e[1], z_mid]]))[0][0] - base) / 1e-3
    dxy = np.linalg.lstsq(J, duv, rcond=None)[0]
    info = {"duv_px": [round(float(v), 1) for v in duv], "dxy_mm": [round(float(v) * 1000, 1) for v in dxy], "blob_px": best[2], "overlap_px": best[0],
            "c_pred": [round(float(v), 1) for v in c_pred], "c_meas": [round(float(v), 1) for v in c_meas], "top_pred": round(top_pred, 1), "top_meas": round(top_meas, 1)}
    return dxy, info


def look_occupancy(image_rgb, T_base_cam, K, square_xy, square_m, board_top, piece_h, empty_frac=0.03, occupied_frac=0.08):
    """Wrist look at ONE square -> True (a piece stands there) / False (empty) / None (cannot tell). Uses the same
    background-vs-foreground test as `locate_piece`; it measures occupancy only, not the piece type."""
    xy, info = locate_piece(image_rgb, T_base_cam, K, square_xy, square_m, board_top, piece_h, min_frac=0.0, max_frac=1.0,
                            max_offset=10.0)
    if "fg_frac" not in info:
        return None
    f = info["fg_frac"]
    return True if f >= occupied_frac else (False if f <= empty_frac else None)
