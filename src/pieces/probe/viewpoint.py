"""Geometric wrist-camera viewpoint for one target square (issue #21; a stated APPROXIMATION: no FK/IK, no joint limits, a point-camera model).
Board frame (mm): origin = board centre, x along the files (a -> h), y along the ranks (1 -> 8), z up; square = 30.9 mm (Kripner's board). A viewpoint is a camera position and a
look-at point; `pose` is the 4x4 camera-to-board transform (camera z = optical axis towards the target, camera x horizontal, y down), the same convention a FK-based module
(src/robot/wrist_cam.py, owned by the IK agent) returns, so the two can be swapped.
Rules: the target is seen at a chosen elevation (default 45 deg, allowed 30-60) from `standoff` mm (default 180 = 15-25 cm); the azimuth is chosen among 8 candidates so that (1) the line
of sight from the camera to the target's mid-height is not blocked by a taller occupied neighbour (pieces = vertical cylinders, radius 9 mm, per-type heights), (2) the camera lies inside
the arm's reach annulus around its base, (3) among the clear candidates the one nearest the base side is preferred (the arm comes in over the board edge, not across the pieces).
If no candidate is clear, the one with the fewest blockers is returned with clear=False (the caller may skip the probe or take a second look from another side)."""
import numpy as np

SQ = 30.9
HEIGHT = {1: 28, 2: 36, 3: 40, 4: 32, 5: 52, 6: 60}  # mm, by type P N B R Q K (approximate wooden set; configurable)
RADIUS = 9.0


def square_xy(s):
    r, f = divmod(int(s), 8)
    return np.array([(f - 3.5) * SQ, (r - 3.5) * SQ])


def piece_height(c):
    return 0.0 if c == 0 else HEIGHT[(c - 1) % 6 + 1]


def blocked(cam, tgt, classes, target_sq):
    """number of occupied neighbours (not the target) whose cylinder the segment cam -> tgt crosses below the piece height"""
    n = 0
    for s in range(64):
        c = classes[s]
        if s == target_sq or c == 0:
            continue
        p = square_xy(s)
        a, b = cam[:2], tgt[:2]
        ab = b - a
        t = np.clip(np.dot(p - a, ab) / max(np.dot(ab, ab), 1e-9), 0, 1)
        d = np.linalg.norm(a + t * ab - p)
        z = cam[2] + t * (tgt[2] - cam[2])
        if d < RADIUS + 3 and z < piece_height(c) + 4:
            n += 1
    return n


def plan_viewpoint(target_sq, classes, base_xy=(0.0, -260.0), reach=(120.0, 420.0), elevation=45.0, standoff=180.0, n_az=8):
    """target_sq 0..63; classes (64,) current best-guess classes (0 empty, 1-12). base_xy = the robot base in the board frame (mm), reach = (min, max) horizontal distance of the camera from the base.
    Returns dict(position, look_at, pose (4,4), elevation, azimuth_deg, clear, blockers, in_reach)."""
    t = square_xy(target_sq)
    h = max(piece_height(classes[target_sq]), 20.0) * 0.6
    tgt = np.array([t[0], t[1], h])
    base = np.asarray(base_xy, float)
    best = None
    for k in range(n_az):
        az = 2 * np.pi * k / n_az
        for el in sorted({elevation, 30.0, 60.0}, key=lambda e: abs(e - elevation)):
            cam = tgt + standoff * np.array([np.cos(np.radians(el)) * np.cos(az), np.cos(np.radians(el)) * np.sin(az), np.sin(np.radians(el))])
            dist = np.linalg.norm(cam[:2] - base)
            in_reach = reach[0] <= dist <= reach[1]
            nb = blocked(cam, tgt, classes, target_sq)
            onboard_pen = 0 if abs(cam[0]) > 4.2 * SQ or abs(cam[1]) > 4.2 * SQ else 1  # prefer to hover outside the board when possible (arm clearance)
            score = (not in_reach, nb, abs(el - elevation) > 1, np.linalg.norm(cam[:2] - base) + 50 * onboard_pen)
            if best is None or score < best[0]:
                best = (score, cam, el, az, nb, in_reach)
    _, cam, el, az, nb, in_reach = best
    z = (tgt - cam) / np.linalg.norm(tgt - cam)
    x = np.cross(z, [0, 0, 1.0])
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    T = np.eye(4)
    T[:3, :3] = np.stack([x, y, z], 1)
    T[:3, 3] = cam
    return dict(position=cam, look_at=tgt, pose=T, elevation=float(el), azimuth_deg=float(np.degrees(az)), clear=nb == 0, blockers=nb, in_reach=bool(in_reach))
