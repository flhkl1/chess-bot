"""Camera and ChArUco coverage on layout_10ft_D.json (pure numpy pinhole, no distortion; the camera MODELS are unknown: option C's
assumption of 81 deg along the 1920 px axis, 1920 x 1080, is used). Cameras ride on the platform at (platform_x, +-75, lens z 676 from rev 13: the bodies hang below the 6 mm head plate) and look at the
middle of their row's board at the platform's x (CH's default_rig: look_at([dx, r*75, 676], [0, r*329, 0]), level roll).

For every platform position (each board's station, and both travel limits) and each camera:
  * playing squares of the camera's own row board whose 4 corners (at board top) are inside the frame with a 20 px margin, seen by BOTH cameras of the pair (min), and the
    centre of every square at piece-top height (37 mm) likewise
  * ChArUco tiles with all 4 corners in frame and at least 3 px per 4 mm marker cell (CH's rule), counted over ALL four cameras
    (the platform is rigid, both pairs count)
Prints JSON lines. Usage: python3 check_layout_10ft_D_cameras.py [layout.json]
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

PX_PER_CELL_MIN = 3.0
CELL_MM = 4.0
MARGIN_PX = 20


def look_at(p, target):
    f = np.asarray(target, float) - p
    f /= np.linalg.norm(f)
    right = np.cross(f, [0, 0, 1.0])
    right /= np.linalg.norm(right)
    down = np.cross(f, right)
    return np.column_stack([right, down, f])


def project(R, p, f, w, h, X):
    d = (np.asarray(X, float) - p) @ R           # camera coordinates (x right, y down, z forward)
    z = d[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        u = f * d[:, 0] / z + w / 2
        v = f * d[:, 1] / z + h / 2
    return u, v, z


def in_frame(u, v, z, w, h):
    return (z > 1) & (u > MARGIN_PX) & (u < w - MARGIN_PX) & (v > MARGIN_PX) & (v < h - MARGIN_PX)


def _rot(axis, deg):
    a = np.radians(deg)
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


def cameras_at(L, xp, yaw=0.0, pitch=0.0):
    cams = []
    for c in L["cameras"]:
        w, h = c["image_px"]
        f = (w / 2) / math.tan(math.radians(c["hfov_deg"] / 2))
        sgn = 1.0 if c["platform_y"] > 0 else -1.0
        near = min(abs(b["y_near"]) for b in L["boards"] if b["row"] == c["row"])        # the row's board near edge (NEAR 78 from rev 11)
        aim = c["aim"] or [0.0, sgn * (near + 254.0), 0.0]
        p = np.array([xp + c["platform_x"], c["platform_y"], c["z_above_table"]])
        R = look_at(p, [xp + aim[0], aim[1], aim[2]])
        if yaw or pitch:                                   # mounting error: pitch about the camera's own right axis, then yaw about the world vertical
            R = _rot([0, 0, 1.0], yaw) @ _rot(R[:, 0], pitch) @ R
        cams.append((c, p, R, f, w, h))
    return cams


def squares_seen(L, board, cam):
    c, p, R, f, w, h = cam
    s, b = board["square_mm"], board["border_mm"]
    z = board["top_z_above_table"]
    sg = 1.0 if board["y_near"] > 0 else -1.0
    x0 = board["centre_x"] - 4 * s
    y0 = board["y_near"] + sg * b                      # playing area starts after the border (near edge)
    pts = np.array([[x0 + i * s, y0 + sg * j * s, z] for j in range(9) for i in range(9)])
    u, v, zz = project(R, p, f, w, h, pts)
    ok = in_frame(u, v, zz, w, h).reshape(9, 9)
    seen = 0
    for j in range(8):
        for i in range(8):
            if ok[j, i] and ok[j, i + 1] and ok[j + 1, i] and ok[j + 1, i + 1]:
                seen += 1
    return seen


def piece_tops_seen(L, board, cam, piece_h=37.0):
    """Squares whose piece-top point (square centre, board top + the tallest piece, option C's 37 mm) is in frame: the far rank is the worst case."""
    c, p, R, f, w, h = cam
    s, b = board["square_mm"], board["border_mm"]
    sg = 1.0 if board["y_near"] > 0 else -1.0
    x0, y0 = board["centre_x"] - 4 * s, board["y_near"] + sg * b
    pts = np.array([[x0 + (i + 0.5) * s, y0 + sg * (j + 0.5) * s, board["top_z_above_table"] + piece_h] for j in range(8) for i in range(8)])
    u, v, zz = project(R, p, f, w, h, pts)
    return int(in_frame(u, v, zz, w, h).sum())


def tiles_seen(L, cams, ztab=0.0):
    out = {}
    for t in L["charuco"]["tiles"]:
        x, y, w_, l_ = t["x"], t["y"], t["w_x"], t["l_y"]
        corners = np.array([[x - w_ / 2, y - l_ / 2, ztab], [x + w_ / 2, y - l_ / 2, ztab], [x + w_ / 2, y + l_ / 2, ztab], [x - w_ / 2, y + l_ / 2, ztab]])
        best = None
        for (c, p, R, f, w, h) in cams:
            u, v, z = project(R, p, f, w, h, corners)
            if not in_frame(u, v, z, w, h).all():
                continue
            # px per mm along the tile's two axes
            ex = np.hypot(u[1] - u[0], v[1] - v[0]) / w_
            ey = np.hypot(u[3] - u[0], v[3] - v[0]) / l_
            ppc = CELL_MM * min(ex, ey)
            if ppc >= PX_PER_CELL_MIN and (best is None or ppc > best):
                best = ppc
        if best is not None:
            out[t["name"]] = round(best, 2)
    return out


def min_hfov_deg(L, piece_h, boards=None, lo=60.0, hi=130.0, err=0.0):
    """Smallest horizontal FOV (deg, 0.1 resolution) at which BOTH cameras of a row see all 64 squares and all 64 piece tops (king height `piece_h` mm) at the board's reading station
    (the rule: boards are read only there). Bisection on the cameras' hfov; boards = list of board dicts (default all)."""
    import copy
    off = L["platform"]["pan_axis_offset"]
    lo_t, hi_t = L["travel"]["platform_centre_x"]
    ok = lambda fov: all(_board_ok(L, fov, b, piece_h, off, lo_t, hi_t, err) for b in (boards or L["boards"]))
    if not ok(hi):
        return None
    while hi - lo > 0.1:
        mid = (lo + hi) / 2
        lo, hi = (lo, mid) if ok(mid) else (mid, hi)
    return round(hi, 1)


def min_lens_z(L, fov, piece_h, boards=None, lo=None, hi=3000.0, err=0.0):
    """Lowest lens height (mm above the table, 1 mm resolution) at which both cameras of every row see all 64 squares and piece tops of `boards` at horizontal FOV `fov` (a taller mast
    looks down more steeply, so it needs less FOV). None if even `hi` is not enough. Same pinhole rule as min_hfov_deg."""
    import copy
    off = L["platform"]["pan_axis_offset"]
    lo_t, hi_t = L["travel"]["platform_centre_x"]
    lo = min(c["z_above_table"] for c in L["cameras"]) if lo is None else lo

    def ok(z):
        K = copy.copy(L)
        K["cameras"] = [dict(c, z_above_table=z) for c in L["cameras"]]
        return all(_board_ok(K, fov, b, piece_h, off, lo_t, hi_t, err) for b in (boards or L["boards"]))
    if ok(lo):
        return round(lo, 0)
    if not ok(hi):
        return None
    while hi - lo > 1.0:
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if not ok(mid) else (lo, mid)
    return float(math.ceil(hi))


def _board_ok(L, fov, b, piece_h, off, lo_t, hi_t, err=0.0):
    """True if every camera of the board's row sees all 64 squares and piece tops; with err > 0 each camera is tried at every combination of yaw and pitch of +-err deg (worst case)."""
    import copy
    K = copy.copy(L)
    K["cameras"] = [dict(c, hfov_deg=fov) for c in L["cameras"]]
    xp = min(max(b["station_pan_x"] - off, lo_t), hi_t)
    combos = [(0.0, 0.0)] if not err else [(y, p) for y in (-err, err) for p in (-err, err)]
    for yaw, pitch in combos:
        cams = [c for c in cameras_at(K, xp, yaw, pitch) if c[0]["row"] == b["row"]]
        if not all(squares_seen(K, b, c) == 64 and piece_tops_seen(K, b, c, piece_h) == 64 for c in cams):
            return False
    return True


def main(path):
    L = json.loads(Path(path).read_text())
    lo, hi = L["travel"]["platform_centre_x"]
    off = L["platform"]["pan_axis_offset"]
    stops = [("limit_lo", lo), ("limit_hi", hi)]
    for b in L["boards"]:
        stops.append((f"station_{b['id']}", min(max(b["station_pan_x"] - off, lo), hi)))
    res = []
    for name, xp in stops:
        cams = [c for c in cameras_at(L, xp)]
        tiles = tiles_seen(L, cams)
        rec = {"rev": L["rev"], "stop": name, "platform_x": round(xp, 1), "tiles": tiles, "n_tiles": len(tiles), "corners": 10 * len(tiles),
               "squares": {}}
        for b in L["boards"]:
            row_cams = [c for c in cams if c[0]["row"] == b["row"]]
            rec["squares"][b["id"]] = min(squares_seen(L, b, c) for c in row_cams)          # a stereo pair needs BOTH cameras to see a square
            rec.setdefault("piece_tops", {})[b["id"]] = min(piece_tops_seen(L, b, c) for c in row_cams)
        res.append(rec)
        print(json.dumps(rec))
    return res


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else Path(__file__).resolve().parents[1] / "layout_10ft_D.json")
