#!/usr/bin/env python3
"""Overhead-camera placement for any board and arm (issue #20).

Keeps Kripner's overhead view as far as the layout allows and adjusts it so the WHOLE board, border included, is in frame.
Frame: PAN-AXIS frame (mm): origin on the shoulder-pan axis, +x = robot's right, +y toward the board, table z = 0, z up. (Kripner's world frame has its origin at the
arm base, 38.8 mm behind the pan axis: subtract 38.8 mm from his y to get this frame; his lens (116, 31, 392) is (116, -7.8, 392) here.)

    from overhead_pose import overhead_pose, default_board_model
    bm  = default_board_model(square_mm=45, border_mm=25, arm="extended")          # or json.load(open("board_model.json"))
    out = overhead_pose(bm, arm="extended", base_xy=(0, 0))                          # arm preset: short | extended | long
    out["eye_mm"], out["look_at_mm"], out["tilt_deg"], out["mount"]["text"]

    python overhead_pose.py --square 45 --border 25 --arm extended [--board-model board_model.json] [--base-dist 70] [--json out.json]

Needs numpy only. The arm keep-out volume is optional: pass `keepout_points` (N,3 mm: every point the arm body can occupy during moves, the clock
press and tray trips; e.g. from your own sim) or let `arm=` build it with armgeom (needs the repo's Kripner checkout under third_party/vla-chess).

Rules (hard unless noted):
  1. whole board in frame: the OUTER edge of the border (and the slab) at least `margin` (default 5%) inside the frame; the king-height volume over
     the playing area inside the frame with at least `top_margin` (default 1%). `include_points` (clock, tray, anything else) must also be in frame.
  2. pixels per square >= `min_px` (default 40 at 1280x720; the smallest = farthest square, sqrt of its projected area).
  3. lens at least `lens_clear` (60 mm) from the arm keep-out volume and the stand (pole + boom) at least `pole_clear` (50 mm); lens height <= `max_height`
     (700 mm); pole setback behind the lens <= `max_setback` (250 mm).
  Soft (cost): stay close to Kripner's view (elevation 57.2 deg at the board centre, lens 29.3 deg to the robot's right of the base-to-board line;
     the search allows elevation 48-64 deg, offset 10-45 deg, any distance by dollying along the view line and a small vertical re-aim) and keep every
     square's elevation inside the good recognition band 45-60 deg (measured accuracy of the current model peaks at 35-50 deg and falls above 55 deg).
If something cannot be met it is relaxed in this order (px, then clearance, then margin never) and listed in out["tradeoffs"].
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
KRIPNER_ELEV, KRIPNER_OFFSET = 57.2, 29.3        # deg: elevation at the board centre; lens offset to the robot's right of the base-board line
# Imaging pose (arm parked out of the camera's way): first results from the IK agent (ik_chess/assets/imaging_poses.json): shoulder_pan -1.9 rad swings the arm sideways
# over the left tray, so the camera sees an empty board. `short` is a PLACEHOLDER (the extended pose). Replace via imaging_q / occluder_points.
IMAGING_Q = {"extended": [-1.9, 0.0, -1.5, -1.5, 0.0, 0.3], "long": [-1.9, 0.5, -1.5, -1.5, 0.0, 0.3], "short": [-1.9, 0.0, -1.5, -1.5, 0.0, 0.3]}
BAND = (45.0, 60.0)                               # good recognition band for the elevation of the camera seen from a square (deg)
PAN_Y = 38.8                                     # pan axis is this far ahead of the arm-base origin (Kripner world frame / URDF base_link)
BASE_DIST = {"short": 114.0 - PAN_Y, "extended": 100.0, "long": 100.0}   # pan-axis to playing-area distance (mm) for borders <= 40 mm; Kripner 114 from his base origin = 75.2 from the pan axis


def recommended_gap(arm, border_mm):
    """Pan axis to playing area (mm): arm agent's layout.recommended_gap (#53): 100 mm for borders <= 40 mm and 113 mm for 41-51 mm (extended, long);
    the stock arm keeps Kripner's 75.2 mm."""
    if arm == "short":
        return BASE_DIST["short"]
    try:                                            # the arm agent's single source of truth (src/robot/arms/layout.py)
        sys.path.insert(0, str(HERE.parents[1] / "robot" / "arms"))
        import layout
        return float(layout.recommended_gap(border_mm))
    except Exception:                               # noqa: BLE001
        return 100.0 if border_mm <= 40 else 113.0


# ----------------------------------------------------------------------------- board and camera
def default_board_model(square_mm=30.9, border_mm=12.0, thickness_mm=23.5, arm="short", base_dist_mm=None, base_xy=(0.0, 0.0)):
    """A board_model.json-style dict in Kripner's layout: board centred on the base x, near edge `base_dist` from the pan axis,
    rank 8 nearest the arm, file h on the robot's left (a1 far right)."""
    S = float(square_mm)
    d = recommended_gap(arm, border_mm) if base_dist_mm is None else float(base_dist_mm)
    cx, cy = base_xy[0], base_xy[1] + d + 4 * S
    z = float(thickness_mm)
    a1 = [cx + 4 * S, cy + 4 * S, z]
    return dict(square_mm=S, border_mm=float(border_mm), thickness_mm=z, top_surface_z_mm=z, center_mm=[cx, cy, z],
                corners_mm=dict(a1=a1, h1=[cx - 4 * S, cy + 4 * S, z], h8=[cx - 4 * S, cy - 4 * S, z], a8=[cx + 4 * S, cy - 4 * S, z]),
                files_dir=[-1.0, 0.0, 0.0], ranks_dir=[0.0, -1.0, 0.0], normal=[0.0, 0.0, 1.0], frame="robot_base")


class _Board:
    def __init__(self, bm):
        self.S = float(bm["square_mm"])
        self.border = float(bm.get("border_mm") or 0.0)
        self.top = float(bm.get("top_surface_z_mm") or bm.get("thickness_mm") or 23.5)
        c = {k: np.array(v, float) for k, v in bm["corners_mm"].items()}
        self.o = c["a1"]
        self.f = np.array(bm["files_dir"], float)[:3]; self.r = np.array(bm["ranks_dir"], float)[:3]
        self.centre = self.o + 4 * self.S * (self.f + self.r)
        self.centre[2] = self.top

    def pt(self, u, v, z=None):
        """Board point: u, v in squares from the a1 corner (0..8 = playing area; negative or >8 = border), z above the playing surface (mm)."""
        p = self.o + np.multiply.outer(u, self.S * self.f) + np.multiply.outer(v, self.S * self.r)
        p = np.asarray(p, float)
        p[..., 2] = self.top + (0 if z is None else z)
        return p

    def square_centre(self, f, r, z=0.0):
        return self.pt(f + .5, r + .5, z)


class _Cam:
    """Rectified pinhole camera, +z forward, image up = world +z projected."""
    def __init__(self, eye, look, hfov=74.9, w=1280, h=720):
        self.eye = np.array(eye, float); self.w, self.h = w, h
        self.f = w / 2 / np.tan(np.radians(hfov / 2))
        z = np.array(look, float) - self.eye; z /= np.linalg.norm(z)
        x = np.cross(z, [0, 0, 1.0]); x /= np.linalg.norm(x)
        y = np.cross(z, x)
        if y[2] > 0:
            x, y = -x, -y
        self.R = np.stack([x, y, z])
        self.t = -self.R @ self.eye

    def proj(self, P):
        Pc = np.asarray(P, float).reshape(-1, 3) @ self.R.T + self.t
        return Pc[:, :2] / Pc[:, 2:3] * self.f + [self.w / 2, self.h / 2], Pc[:, 2]


def _inside(p, z, w, h, m):
    return bool((z > 20).all() and (p[:, 0] >= m * w).all() and (p[:, 0] <= (1 - m) * w).all() and (p[:, 1] >= m * h).all() and (p[:, 1] <= (1 - m) * h).all())


# ----------------------------------------------------------------------------- metrics for one camera
def evaluate(bd: _Board, cam: _Cam, king_mm, include_points=None, margin=0.05, top_margin=0.01):
    b = bd.border / bd.S
    outer = bd.pt(np.array([-b, 8 + b, 8 + b, -b]), np.array([-b, -b, 8 + b, 8 + b]), 0.0)
    slab = np.vstack([outer, bd.pt(np.array([-b, 8 + b, 8 + b, -b]), np.array([-b, -b, 8 + b, 8 + b]), -bd.top)])
    tops = bd.pt(np.array([0, 8, 8, 0, 4, 4, 0, 8.0]), np.array([0, 0, 8, 8, 0, 8, 4, 4.0]), king_mm)
    p1, z1 = cam.proj(slab)
    p2, z2 = cam.proj(tops)
    in_board = _inside(p1, z1, cam.w, cam.h, margin)
    in_tops = _inside(p2, z2, cam.w, cam.h, top_margin)
    in_incl = True
    if include_points is not None and len(include_points):
        p3, z3 = cam.proj(include_points)
        in_incl = _inside(p3, z3, cam.w, cam.h, top_margin)
    margin_px = float(min(p1[:, 0].min() / cam.w, 1 - p1[:, 0].max() / cam.w, p1[:, 1].min() / cam.h, 1 - p1[:, 1].max() / cam.h)) if (z1 > 0).all() else -1
    px = np.zeros((8, 8)); el = np.zeros((8, 8))
    for r in range(8):
        for f in range(8):
            q, _ = cam.proj(np.array([bd.pt(f, r + .5), bd.pt(f + 1, r + .5), bd.pt(f + .5, r), bd.pt(f + .5, r + 1)]))
            px[r, f] = 0.5 * (np.linalg.norm(q[0] - q[1]) + np.linalg.norm(q[2] - q[3]))
            c = bd.square_centre(f, r, 0.35 * king_mm)
            el[r, f] = np.degrees(np.arctan2(cam.eye[2] - c[2], np.hypot(*(cam.eye[:2] - c[:2]))))
    out_of_band = np.maximum(0, np.maximum(BAND[0] - el, el - BAND[1]))
    return dict(in_board=in_board, in_tops=in_tops, in_include=in_incl, margin_frac=margin_px, px_min=float(px.min()), px_mean=float(px.mean()),
                px=px, elev=el, frac_in_band=float(((el >= BAND[0]) & (el <= BAND[1])).mean()), frac_over60=float((el > BAND[1]).mean()),
                frac_under45=float((el < BAND[0]).mean()), mean_out_deg=float(out_of_band.mean()), elev_min=float(el.min()), elev_max=float(el.max()))


# ----------------------------------------------------------------------------- arm keep-out
def arm_keepout(arm, bm, base_xy=(0.0, 0.0), regions=(), n_sample=100000, keep=0.3):
    """Sampled points (mm) of every place the arm body goes: poses with the tip over the playing area + 80 mm, over the extra regions
    (clock press, trays: (xmin, xmax, ymin, ymax) mm, tip z below 160) and the parked pose. Needs armgeom (Kripner checkout)."""
    sys.path.insert(0, str(HERE))
    import armgeom
    armgeom.use_urdf(_arm_model(arm))
    bd = _Board(bm)
    xs = [bd.pt(u, v)[0] for u in (0, 8) for v in (0, 8)]; ys = [bd.pt(u, v)[1] for u in (0, 8) for v in (0, 8)]
    m = 80.0
    reach = ((min(xs) - m - base_xy[0], max(xs) + m - base_xy[0]), (min(ys) - m - base_xy[1], max(ys) + m - base_xy[1]))
    reach = (reach[0], (reach[1][0] + PAN_Y, reach[1][1] + PAN_Y))             # armgeom's frame has its origin at the arm base, PAN_Y behind the pan axis
    P, n, nb = armgeom.swept_points(n_sample=n_sample, reach_xy=reach, regions=[(a - base_xy[0], b - base_xy[0], c - base_xy[1] + PAN_Y, d - base_xy[1] + PAN_Y) for a, b, c, d in regions], keep=keep, poses=("HOME",))
    return P + np.array([base_xy[0], base_xy[1] - PAN_Y, 0.0])


def _arm_model(arm):
    """Preset name (short/extended/long) or a custom arm "ext:U,F" (upper and forearm extensions in mm beyond stock, e.g. ext:140,150 = the pi0.5 long arm):
    returns what armgeom.use_urdf accepts. Custom URDFs are generated with src/robot/arms/make_arm.py next to the other arm files (untracked)."""
    if not str(arm).startswith("ext:"):
        return arm
    u, f = (float(v) for v in str(arm)[4:].split(","))
    urdf = HERE.parents[1] / "robot" / "arms" / f"so101_ext{u:g}_{f:g}.urdf"
    if not urdf.exists():
        sys.path.insert(0, str(HERE.parents[1] / "robot" / "arms"))
        import make_arm
        make_arm.build(u, f, name=f"ext{u:g}_{f:g}")
    return urdf


def load_imaging_pose(path, arm, square_mm, border_mm, robot="0"):
    """Joint values (6, rad) of the parked/imaging pose for this layout from the IK agent's imaging_poses.json (key "arm|square|border"), or None."""
    d = json.load(open(path))
    k = f"{arm}|{float(square_mm):.1f}|{border_mm:g}"
    return d[k]["poses"][robot][0] if k in d else None


def arm_surface_points(arm, imaging_q=None, base_xy=(0.0, 0.0), n=30000, seed=0):
    """Dense surface points (mm, robot frame) of the arm mesh in its imaging pose. imaging_q = 6 joint values (rad; shoulder_pan, shoulder_lift,
    elbow_flex, wrist_flex, wrist_roll, gripper) in the make_arm URDF convention; None = HOME from Kripner's tick calibration (PLACEHOLDER).
    Returns (points, note)."""
    sys.path.insert(0, str(HERE))
    import armgeom
    armgeom.use_urdf(_arm_model(arm))
    if isinstance(imaging_q, str) and imaging_q.lower() == "home":
        q5, jaw = armgeom.pose_q("HOME"); note = "imaging pose = folded HOME (Kripner ticks)"
    elif imaging_q is None:
        imaging_q = IMAGING_Q.get(arm, IMAGING_Q["long"]); q5, jaw = np.asarray(imaging_q[:5], float), float(imaging_q[5])
        note = "imaging pose = " + ("PLACEHOLDER (extended pose)" if arm == "short" else "IK agent's first result") + f" {imaging_q}; pass imaging_q to override"
    else:
        q5, jaw = np.asarray(imaging_q[:5], float), float(imaging_q[5]) if len(imaging_q) > 5 else 0.5; note = "imaging pose from imaging_q"
    V, F = armgeom.arm_mesh(q5, jaw)
    A, B, C = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    area = 0.5 * np.linalg.norm(np.cross(B - A, C - A), axis=1)
    rng = np.random.default_rng(seed)
    idx = rng.choice(len(F), n, p=area / area.sum())
    r1, r2 = rng.random(n), rng.random(n)
    sq = np.sqrt(r1)
    P = (1 - sq)[:, None] * A[idx] + (sq * (1 - r2))[:, None] * B[idx] + (sq * r2)[:, None] * C[idx]
    return P + np.array([base_xy[0], base_xy[1] - PAN_Y, 0.0]), note


def occluded_squares(bd, cam, occ_pts, king, radius_px=4.0, tol_mm=3.0):
    """8x8 bool [rank-1][file]: a square is hidden when the arm (surface points) lies between the camera and at least 2 of 3 points of its piece column
    (heights 0.15/0.5/0.85 of the king). `hits` counts the squares touched at all."""
    from scipy.spatial import cKDTree
    pa, za = cam.proj(occ_pts)
    ok = za > 20
    tree = cKDTree(pa[ok]); zs = za[ok]
    hid = np.zeros((8, 8), bool); touched = np.zeros((8, 8), bool)
    for r in range(8):
        for f in range(8):
            cnt = 0
            for hz in (0.15, 0.5, 0.85):
                p, z = cam.proj(bd.square_centre(f, r, hz * king))
                near = tree.query_ball_point(p[0], radius_px)
                if near and (zs[near] < z[0] - tol_mm).any():
                    cnt += 1
            hid[r, f] = cnt >= 2; touched[r, f] = cnt >= 1
    return hid, touched


def _tree(P):
    from scipy.spatial import cKDTree
    return cKDTree(P)


# ----------------------------------------------------------------------------- the search
def _frame_points(bd, king, include):
    b = bd.border / bd.S
    uu, vv = np.array([-b, 8 + b, 8 + b, -b]), np.array([-b, -b, 8 + b, 8 + b])
    slab = np.vstack([bd.pt(uu, vv, 0.0), bd.pt(uu, vv, -bd.top)])
    tops = bd.pt(np.array([0, 8, 8, 0, 4, 4, 0, 8.0]), np.array([0, 0, 8, 8, 0, 8, 4, 4.0]), king)
    return slab, tops, (None if include is None else np.asarray(include, float).reshape(-1, 3))


def _fits(pts, cam, margin, top_margin):
    slab, tops, inc = pts
    p, z = cam.proj(slab)
    if not _inside(p, z, cam.w, cam.h, margin):
        return False
    p, z = cam.proj(tops)
    if not _inside(p, z, cam.w, cam.h, top_margin):
        return False
    if inc is not None and len(inc):
        p, z = cam.proj(inc)
        return _inside(p, z, cam.w, cam.h, top_margin)
    return True


def _fit_distance(bd, eye_dir, aim, king, hfov, w, h, include, margin, top_margin, lo=60.0, hi=4000.0, pts=None):
    """Smallest distance from the board centre along eye_dir at which the board, border, tops and include points are in frame (None if never)."""
    pts = pts or _frame_points(bd, king, include)
    ok = lambda d: _fits(pts, _Cam(bd.centre + d * eye_dir, aim, hfov, w, h), margin, top_margin)  # noqa: E731
    if not ok(hi):
        return None
    for _ in range(22):
        mid = (lo + hi) / 2
        if ok(mid):
            hi = mid
        else:
            lo = mid
    return hi


def overhead_pose(board_model, arm="short", base_xy=(0.0, 0.0), hfov_deg=74.9, image_size=(1280, 720), king_mm=None, margin=0.05, top_margin=0.01,
                  min_px=40.0, lens_clear=60.0, pole_clear=50.0, max_height=700.0, max_setback=250.0, keepout_points=None, keepout_regions=(),
                  include_points=None, max_dist_factor=1.5, search=None, imaging_q=None, occluder_points=None):
    """Return the overhead camera pose for a board model. See the module docstring. `keepout_points`: (N,3) mm or None (then built from `arm` if armgeom is available,
    else no arm check is made and out["checks"]["arm"] says so)."""
    bd = _Board(board_model)
    w, h = image_size
    king = float(king_mm) if king_mm else max(63.0, 1.67 * bd.S)
    base = np.array([base_xy[0], base_xy[1], 0.0])
    inc = None if include_points is None else np.asarray(include_points, float).reshape(-1, 3)
    arm_note = None
    tree = None
    occ_pts, occ_note = occluder_points, ("imaging pose from occluder_points" if occluder_points is not None else None)
    if occ_pts is None and arm:
        try:
            occ_pts, occ_note = arm_surface_points(arm, imaging_q, base_xy)
        except Exception as e:                      # noqa: BLE001
            occ_note = f"imaging-pose occlusion not checked ({type(e).__name__}: {e})"
    if occ_pts is not None:
        occ_pts = np.asarray(occ_pts, float)
        max_dist_factor = max(max_dist_factor, 2.0)
    if keepout_points is None and arm:
        try:
            keepout_points = arm_keepout(arm, board_model, base_xy, keepout_regions)
        except Exception as e:                      # noqa: BLE001
            arm_note = f"arm keep-out not computed ({type(e).__name__}: {e}); pass keepout_points"
    if keepout_points is not None and len(keepout_points):
        kp = np.asarray(keepout_points, float)
        if occ_pts is not None:          # the parked arm itself (a ~500 mm tower beside the base) is also a keep-out for the lens and the stand
            kp = np.vstack([kp, np.asarray(occ_pts, float)])
        tree = _tree(kp)
    elif occ_pts is not None:
        tree = _tree(np.asarray(occ_pts, float))
    # reference view direction: board centre -> lens, horizontal bearing = base direction rotated toward the robot's right by 29.3 deg
    to_base = base[:2] - bd.centre[:2]
    to_base /= np.linalg.norm(to_base)
    sp = search or (dict(elev=np.arange(46, 65, 2.0), off=np.arange(10, 46, 5.0), dz=np.arange(-120, 161, 40.0), dist=(1.0, 1.1, 1.2, 1.35, 1.5)) if occ_pts is None else
                    dict(elev=np.arange(46, 77, 3.0), off=np.arange(5, 66, 10.0), dz=np.arange(-120, 161, 40.0), dist=(1.0, 1.15, 1.3, 1.5, 1.75, 2.0)))
    fp = _frame_points(bd, king, inc)
    cands = []
    for e in sp["elev"]:
        for off in sp["off"]:
            th = np.radians(off)
            hz = np.array([np.cos(th) * to_base[0] - np.sin(th) * to_base[1], np.sin(th) * to_base[0] + np.cos(th) * to_base[1]])   # CCW rotation: toward +x for to_base=(0,-1)
            dirv = np.array([hz[0] * np.cos(np.radians(e)), hz[1] * np.cos(np.radians(e)), np.sin(np.radians(e))])
            best = None
            for dz in sp["dz"]:
                aim = bd.centre + [0, 0, dz]
                d0 = _fit_distance(bd, dirv, aim, king, hfov_deg, w, h, inc, margin, top_margin, pts=fp)
                if d0 is not None and (best is None or d0 < best[0]):
                    best = (d0, dz)
            if best is None:
                continue
            d0, dz = best
            aim = bd.centre + [0, 0, dz]
            for fct in sp["dist"]:
                if fct > max_dist_factor:
                    continue
                d = d0 * fct
                eye = bd.centre + d * dirv
                cam = _Cam(eye, aim, hfov_deg, w, h)
                ev = evaluate(bd, cam, king, inc, margin, top_margin)
                if not (ev["in_board"] and ev["in_tops"] and ev["in_include"]):
                    continue
                lc = float(tree.query(eye)[0]) if tree is not None else np.inf
                cands.append(dict(hid=None, touched=None, elev=float(e), off=float(off), dz=float(dz), fct=float(fct), eye=eye, aim=aim, cam=cam, ev=ev, lens_clear=lc, dirv=dirv))
    if not cands:
        raise RuntimeError("no placement keeps the whole board in frame with this lens; widen the lens or reduce the board")
    # pole setback: smallest setback (along the view line away from the board, horizontal) with pole and boom clear of the keep-out volume
    def stand(c):
        if tree is None:
            return 0.0, np.inf, np.inf
        away = np.array([c["dirv"][0], c["dirv"][1]]); away /= np.linalg.norm(away)
        for b in np.arange(0, max_setback + 1, 20.0):
            px_, py_ = c["eye"][:2] + b * away
            pole = np.c_[np.full(31, px_), np.full(31, py_), np.linspace(0, c["eye"][2], 31)]
            t = np.linspace(0, 1, 16)[:, None]
            boom = np.c_[px_ + t[:, 0] * (c["eye"][0] - px_), py_ + t[:, 0] * (c["eye"][1] - py_), np.full(16, c["eye"][2])]
            dp, db = float(tree.query(pole)[0].min()), float(tree.query(boom)[0].min())
            if min(dp, db) >= pole_clear:
                return float(b), dp, db
        return None, dp, db
    # costs
    for c in cands:
        ev = c["ev"]
        c["dev"] = abs(c["elev"] - KRIPNER_ELEV) / 10 + abs(c["off"] - KRIPNER_OFFSET) / 30 + (c["fct"] - 1) * 0.5
        c["viol"] = dict(px=max(0.0, min_px - ev["px_min"]) / min_px, lens=0.0 if c["lens_clear"] >= lens_clear else (lens_clear - c["lens_clear"]) / lens_clear,
                         height=max(0.0, c["eye"][2] - max_height) / max_height, hidden=(0.0 if c["hid"] is None else float(c["hid"].sum()) / 8))
        c["cost"] = c["dev"] + 3.0 * ev["mean_out_deg"] / 15 + 1.0 * ev["frac_over60"] + 50 * sum(c["viol"].values()) + 500 * c["viol"]["px"]
    cands.sort(key=lambda c: c["cost"])
    if occ_pts is not None:      # imaging-pose occlusion, evaluated lazily on the cheapest candidates until one has no hidden square
        done = 0
        while done < len(cands):
            for c in cands[done:done + 60]:
                c["hid"], c["touched"] = occluded_squares(bd, c["cam"], occ_pts, king)
                c["viol"]["hidden"] = float(c["hid"].sum()) / 8
                c["cost"] += 50 * c["viol"]["hidden"]
            done += 60
            cands[:done] = sorted(cands[:done], key=lambda c: c["cost"])
            if any(not c["hid"].any() for c in cands[:done]) and cands[0]["cost"] <= cands[min(done, len(cands)) - 1]["cost"]:
                break
        cands = cands[:done]
    top = None
    for c in cands[:40]:
        sb, dp, db = stand(c)
        c["setback"], c["pole"], c["boom"] = sb, dp, db
        if sb is None:
            c["cost"] += 50 * max(0.0, pole_clear - min(dp, db)) / pole_clear
    cands.sort(key=lambda c: c["cost"])
    c = cands[0]
    ev = c["ev"]
    eye, aim = c["eye"], c["aim"]
    cam = c["cam"]
    d = aim - eye
    tilt = float(np.degrees(np.arctan2(-d[2], np.hypot(d[0], d[1]))))
    heading = float(np.degrees(np.arctan2(d[0], d[1])))            # deg clockwise from +y (toward the board), seen from above
    b = bd.border / bd.S
    corners = {"playing_area": {n: [round(float(v), 1) for v in cam.proj(bd.pt(u, vv, 0.0))[0][0]] for n, (u, vv) in dict(a1=(0, 0), h1=(8, 0), h8=(8, 8), a8=(0, 8)).items()},
               "outer_border": {n: [round(float(v), 1) for v in cam.proj(bd.pt(u, vv, 0.0))[0][0]] for n, (u, vv) in dict(a1=(-b, -b), h1=(8 + b, -b), h8=(8 + b, 8 + b), a8=(-b, 8 + b)).items()}}
    viol = {k: v for k, v in c["viol"].items() if v > 0}
    tradeoffs = []
    if c["hid"] is not None and c["hid"].any():
        tradeoffs.append(f"imaging-pose occlusion: the arm hides {int(c['hid'].sum())} squares ({', '.join('abcdefgh'[f] + str(r + 1) for r in range(8) for f in range(8) if c['hid'][r, f])}) in this pose: re-pose the arm for imaging or accept")
    if ev["px_min"] < min_px:
        tradeoffs.append(f"pixels per square: smallest {ev['px_min']:.0f} px < {min_px:.0f} (board too large for this lens at a distance that fits it; use a wider lens or accept)")
    if tree is not None and c["lens_clear"] < lens_clear:
        tradeoffs.append(f"arm: lens only {c['lens_clear']:.0f} mm from the arm volume (< {lens_clear:.0f})")
    if tree is not None and c.get("setback") is None:
        tradeoffs.append(f"arm: no pole setback up to {max_setback:.0f} mm keeps the stand >= {pole_clear:.0f} mm from the arm (best pole {c['pole']:.0f}, boom {c['boom']:.0f} mm)")
    if c["eye"][2] > max_height:
        tradeoffs.append(f"mount height {c['eye'][2]:.0f} mm > {max_height:.0f} mm")
    if ev["frac_in_band"] < 0.7:
        tradeoffs.append(f"recognition angle: {100 * ev['frac_over60']:.0f}% of squares above {BAND[1]:.0f} deg and {100 * ev['frac_under45']:.0f}% below {BAND[0]:.0f} deg (range {ev['elev_min']:.0f}-{ev['elev_max']:.0f}); the near squares are steep because the camera sits behind the robot")
    if abs(c["elev"] - KRIPNER_ELEV) > 3 or abs(c["off"] - KRIPNER_OFFSET) > 8 or c["fct"] > 1.3:
        tradeoffs.append(f"view differs from Kripner's: elevation {c['elev']:.0f} (57.2), offset {c['off']:.0f} deg (29.3), dolly x{c['fct']:.2f} of the closest fit; the pi0.5 input shifts accordingly")
    sb = c.get("setback")
    away = np.array(c["dirv"][:2]); away /= np.linalg.norm(away)
    pole_base = (eye[:2] + (sb or 0) * away).round(0).tolist()
    fovy = float(np.degrees(2 * np.arctan(np.tan(np.radians(hfov_deg) / 2) * h / w)))
    text = (f"Lens at ({eye[0]:.0f}, {eye[1]:.0f}, {eye[2]:.0f}) mm in the robot frame (pan axis = origin, +x = robot's right, +y toward the board): "
            f"{abs(eye[0]):.0f} mm to the robot's {'right' if eye[0] >= 0 else 'left'} of the base axis, {eye[1]:.0f} mm {'toward' if eye[1] >= 0 else 'behind'} the board from it, {eye[2]:.0f} mm above the table.\n"
            f"Tilt the optical axis {tilt:.0f} deg below horizontal and point it at ({aim[0]:.0f}, {aim[1]:.0f}, {aim[2]:.0f}) mm (that is {aim[2] - bd.centre[2]:+.0f} mm in z from the board centre: a small re-aim so the board fills the frame); the lens looks {abs(heading):.0f} deg to the robot's {'left' if heading < 0 else 'right'} of straight ahead (+y).\n"
            + (f"Stand: vertical pole at ({pole_base[0]:.0f}, {pole_base[1]:.0f}) mm (set back {sb:.0f} mm behind the lens along the view line) plus a horizontal boom to the lens; pole {c['pole']:.0f} mm and boom {c['boom']:.0f} mm from the arm volume.\n" if tree is not None and sb is not None else
               "Stand: arm clearance of the stand was not satisfied or not checked; see tradeoffs.\n")
            + f"Check in the live undistorted view ({w}x{h}, {hfov_deg:g} deg HFOV): outer border corners at {corners['outer_border']}, playing-area corners at {corners['playing_area']}; "
              f"every square at least {ev['px_min']:.0f} px, border at least {100 * margin:.0f}% inside the frame. Fix focus, then calibrate with ChArUco (#35).")
    return dict(eye_mm=[round(float(v), 1) for v in eye], look_at_mm=[round(float(v), 1) for v in aim], tilt_deg=round(tilt, 1), heading_deg=round(heading, 1),
                elev_board_centre_deg=round(c["elev"], 1), azimuth_offset_deg=round(c["off"], 1), dolly_factor=c["fct"], hfov_deg=hfov_deg, image_size=[w, h],
                fovy_deg=round(fovy, 2), eye_rel_board_centre_mm=[round(float(v), 1) for v in eye - bd.centre], look_rel_board_centre_mm=[round(float(v), 1) for v in aim - bd.centre],
                king_mm=king, board=dict(square_mm=bd.S, border_mm=bd.border, top_mm=bd.top, centre_mm=[round(float(v), 1) for v in bd.centre]),
                metrics=dict(px_min=round(ev["px_min"], 1), px_mean=round(ev["px_mean"], 1), margin_frac=round(ev["margin_frac"], 3), frac_in_band=round(ev["frac_in_band"], 3),
                             frac_over60=round(ev["frac_over60"], 3), frac_under45=round(ev["frac_under45"], 3), elev_min=round(ev["elev_min"], 1), elev_max=round(ev["elev_max"], 1)),
                elevation_map_deg=np.round(ev["elev"], 1).tolist(), px_map=np.round(ev["px"], 1).tolist(), index="[rank-1][file a=0..h=7]",
                checks=dict(whole_board_in_frame=bool(ev["in_board"]), tops_in_frame=bool(ev["in_tops"]), include_in_frame=bool(ev["in_include"]), px_ok=bool(ev["px_min"] >= min_px),
                            arm=("not checked" if tree is None else dict(lens_to_keepout_mm=round(c["lens_clear"], 1), pole_mm=round(c["pole"], 1), boom_mm=round(c["boom"], 1), setback_mm=sb)),
                            arm_note=arm_note, height_ok=bool(eye[2] <= max_height),
                            imaging_occlusion=(None if c["hid"] is None else dict(hidden_squares=int(c["hid"].sum()), touched_squares=int(c["touched"].sum()), note=occ_note))),
                corners_px=corners, tradeoffs=tradeoffs, mount=dict(text=text, pole_base_xy_mm=pole_base, setback_mm=sb, lens_height_mm=round(float(eye[2]), 0)),
                reference=dict(elev_deg=KRIPNER_ELEV, offset_deg=KRIPNER_OFFSET, band_deg=list(BAND), min_px=min_px, margin=margin))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--board-model"); ap.add_argument("--square", type=float, default=30.9); ap.add_argument("--border", type=float, default=12.0)
    ap.add_argument("--thickness", type=float, default=23.5); ap.add_argument("--arm", default="short", help="short | extended | long | ext:U,F (e.g. ext:140,150) | none")
    ap.add_argument("--base-dist", type=float, help="pan axis to playing-area near edge (mm); default per arm"); ap.add_argument("--base-x", type=float, default=0.0)
    ap.add_argument("--hfov", type=float, default=74.9); ap.add_argument("--size", default="1280x720"); ap.add_argument("--min-px", type=float, default=40.0)
    ap.add_argument("--margin", type=float, default=0.05); ap.add_argument("--no-arm-check", action="store_true"); ap.add_argument("--json"); ap.add_argument("--imaging-poses", help="imaging_poses.json of the IK agent (key arm|square|border, robot 0)")
    a = ap.parse_args()
    arm = None if a.arm == "none" or a.no_arm_check else a.arm
    bm = json.load(open(a.board_model)) if a.board_model else default_board_model(a.square, a.border, a.thickness, a.arm if a.arm != "none" else "short", a.base_dist, (a.base_x, 0.0))
    w, h = (int(v) for v in a.size.split("x"))
    iq = load_imaging_pose(a.imaging_poses, a.arm, a.square, a.border) if a.imaging_poses and arm else None
    if a.imaging_poses and arm and iq is None:
        print(f"note: no imaging pose for {a.arm}|{a.square:.1f}|{a.border:g} in {a.imaging_poses}; using the default for the preset")
    out = overhead_pose(bm, arm=arm, base_xy=(a.base_x, 0.0), hfov_deg=a.hfov, image_size=(w, h), min_px=a.min_px, margin=a.margin, imaging_q=iq)
    print(out["mount"]["text"])
    print(f"\nelevation at board centre {out['elev_board_centre_deg']} deg (Kripner 57.2), offset {out['azimuth_offset_deg']} deg (29.3), dolly x{out['dolly_factor']}; metrics {out['metrics']}")
    for t in out["tradeoffs"]:
        print("TRADE-OFF:", t)
    if a.json:
        json.dump(out, open(a.json, "w"), indent=1)


if __name__ == "__main__":
    main()
