"""Imaging (parking) pose of an arm: a pose in which the arm does not hide the board from the overhead camera and is not in
self-collision. Occlusion is measured in the camera's own render with MuJoCo segmentation: sample points on every square
(corners, centre, and a point at mid piece height); a square is 'partly occluded' when any sample is hidden by an arm geom and
'fully occluded' when all are."""
from __future__ import annotations

import itertools

import mujoco
import numpy as np

from .vision import project


def _arm_geom_mask(model, robots):
    ids = set()
    for rb in robots:
        for b in range(model.nbody):
            x = b
            while x > 0:
                if x == rb["base"]:
                    ids.add(b)
                    break
                x = model.body_parentid[x]
    return np.isin(model.geom_bodyid, list(ids))


def square_samples(L):
    pts, owner = [], []
    for f in "abcdefgh":
        for r in "12345678":
            sq = f + r
            c = L.square_xy(sq)
            for dx, dy in ((0, 0), (0.35, 0.35), (-0.35, 0.35), (0.35, -0.35), (-0.35, -0.35)):
                pts.append([c[0] + dx * L.square, c[1] + dy * L.square, L.board_top])
                owner.append(sq)
            pts.append([c[0], c[1], L.board_top + 0.5 * L.tallest])         # mid height of the tallest real piece
            owner.append(sq)
    return np.array(pts), np.array(owner)


class Occlusion:
    def __init__(self, world, cam="overhead", size=(640, 360)):
        self.w, self.cam, self.size = world, cam, size
        self.r = mujoco.Renderer(world.m, size[1], size[0])
        self.r.enable_segmentation_rendering()
        self.arm_g = _arm_geom_mask(world.m, world.meta["robots"])
        self.pts, self.owner = square_samples(world.L)
        cid = world.m.camera(cam).id
        self.fovy = float(world.m.cam_fovy[cid])

    def measure(self):
        """-> (% squares partly occluded, % fully occluded) by ANY arm, from the current data state."""
        w = self.w
        mujoco.mj_forward(w.m, w.d)
        self.r.update_scene(w.d, camera=self.cam)
        seg = self.r.render()
        gid = seg[:, :, 0]
        typ = seg[:, :, 1]
        cid = w.m.camera(self.cam).id
        R, t = w.d.cam_xmat[cid].reshape(3, 3), w.d.cam_xpos[cid]
        px, depth = project(self.pts, R, t, self.fovy, self.size)
        u = np.clip(px[:, 0].astype(int), 0, self.size[0] - 1)
        v = np.clip(px[:, 1].astype(int), 0, self.size[1] - 1)
        hit_geom = gid[v, u]
        is_geom = typ[v, u] == int(mujoco.mjtObj.mjOBJ_GEOM)
        occl = np.array([is_geom[i] and hit_geom[i] >= 0 and self.arm_g[hit_geom[i]] for i in range(len(self.pts))])
        part, full = 0, 0
        for sq in np.unique(self.owner):
            o = occl[self.owner == sq]
            part += o.any()
            full += o.all()
        return 100.0 * part / 64, 100.0 * full / 64


# ---- lookup of precomputed imaging poses (scripts/find_imaging_pose.py -> scripts/imaging_merge.py) ----------------------------
import json as _json
from pathlib import Path as _Path

POSES_FILE = _Path(__file__).resolve().parent / "assets" / "imaging_poses.json"


def lookup_cooldown(L, arm):
    """-> [q_robot0, q_robot1] of the COOL-DOWN pose (power-off equilibrium: lift on its stop, forearm folded; torque can be switched off there
    for breaks and long idles) for the nearest precomputed layout of this arm, or None."""
    from .scene import arm_name
    if not POSES_FILE.exists():
        return None
    tab = _json.load(open(POSES_FILE))
    a = arm_name(arm)
    cands = [(abs(v["square"] - L.square) * 1000 + abs(v["border"] - L.border) * 100, v) for v in tab.values() if arm_name(v["arm"]) == a and v.get("cooldown")]
    if not cands:
        return None
    v = min(cands, key=lambda c: c[0])[1]
    return [np.array(v["cooldown"][str(k)]) for k in (0, 1)]


HOME_CENTER_FILE = _Path(__file__).resolve().parent / "assets" / "home_center.json"


def lookup_center(L, arm):
    """-> dict(q=[6 joints], powered_only=bool, ...) of the CENTRED, retracted home pose (scripts/find_center_home.py) for this exact layout (square within 0.5 mm, border within 1 mm,
    same arm), or None. Never the nearest layout: the pose was validated (clearances, power-off fall, anti-tip) at its own layout only (issue #113)."""
    from .scene import arm_name
    if not HOME_CENTER_FILE.exists():
        return None
    a = arm_name(arm)
    for v in _json.load(open(HOME_CENTER_FILE)).values():
        if arm_name(v["arm"]) == a and abs(v["square"] - L.square) < 0.0005 and abs(v["border"] - L.border) < 0.001:
            return v
    return None


def lookup(L, arm):
    """-> [q_robot0, q_robot1] (6-vectors) for the nearest precomputed configuration of this arm, or None."""
    from .scene import arm_name
    if not POSES_FILE.exists():
        return None
    tab = _json.load(open(POSES_FILE))
    a = arm_name(arm)
    cands = [(abs(v["square"] - L.square) * 1000 + abs(v["border"] - L.border) * 100, v) for v in tab.values() if arm_name(v["arm"]) == a]
    if not cands:
        return None
    v = min(cands, key=lambda c: c[0])[1]
    return [np.array(v["poses"][str(k)][0]) for k in (0, 1)]


# ---- stricter occlusion: board + border + piece volume, depth-tested, in any camera ---------------------------------------------
class BorderOcclusion:
    """Does any arm geometry hide the board, its border or the volume the pieces occupy, as seen by camera `cam`? Dense 3D sample
    points (spacing `step`): the outer border rectangle at the board surface, the playing area at mid and at king height. A point is
    hidden when the nearest surface at its pixel is an arm geom AND that surface is nearer than the point (depth test), so an arm
    behind or beside the board does not count. Also returns `margin_px`: image distance from the arm's pixels to the nearest sample
    (robustness to calibration error; inf when the arm is not in view)."""

    def __init__(self, world, cam="overhead", size=(960, 540), step=0.006, ring_ok=False):
        self.w, self.cam, self.size, self.ring_ok = world, cam, size, ring_ok
        self.rs = mujoco.Renderer(world.m, size[1], size[0])
        self.rs.enable_segmentation_rendering()
        self.rd = mujoco.Renderer(world.m, size[1], size[0])
        self.rd.enable_depth_rendering()
        self.arm_g = _arm_geom_mask(world.m, world.meta["robots"])
        self.arm_g_all = self.arm_g
        self.arm_g_k = [_arm_geom_mask(world.m, [r]) for r in world.meta["robots"]]
        L = world.L
        h = 4 * L.square + L.border
        c = np.asarray(L.center, float)
        gx = np.arange(-h, h + 1e-9, step)
        pts = []
        X, Y = np.meshgrid(gx, gx)
        border = np.c_[X.ravel() + c[0], Y.ravel() + c[1], np.full(X.size, L.board_top)]
        pts.append(border)
        kh = L.tallest + 0.012                 # the real tallest piece (+12 mm)
        half = 4 * L.square
        ix = np.abs(X.ravel()) <= half
        iy = np.abs(Y.ravel()) <= half
        inner = np.c_[X.ravel()[ix & iy] + c[0], Y.ravel()[ix & iy] + c[1]]
        for f in (0.5, 1.0):
            pts.append(np.c_[inner, np.full(len(inner), L.board_top + f * kh)])
        self.pts = np.vstack(pts)
        self.ring = np.zeros(len(self.pts), bool)
        self.ring[:len(border)] = ~(ix & iy)         # outer border ring (outside the playing area)
        self.n_surface = len(border)                 # the first block lies on the board surface: an arm pixel there is always in front
        self.fovy = float(world.m.cam_fovy[world.m.camera(cam).id])

    def measure(self, only=None):
        """`only` = robot index: count only that robot's geoms as occluders (the other robot is still rendered)."""
        self.arm_g = self.arm_g_all if only is None else self.arm_g_k[only]
        w = self.w
        mujoco.mj_forward(w.m, w.d)
        self.rs.update_scene(w.d, camera=self.cam)
        seg = self.rs.render()
        self.rd.update_scene(w.d, camera=self.cam)
        dep = self.rd.render()
        cid = w.m.camera(self.cam).id
        R, t = w.d.cam_xmat[cid].reshape(3, 3), w.d.cam_xpos[cid]
        px, z = project(self.pts, R, t, self.fovy, self.size)
        u, v = np.round(px[:, 0]).astype(int), np.round(px[:, 1]).astype(int)
        inside = (u >= 0) & (u < self.size[0]) & (v >= 0) & (v < self.size[1])
        u, v = np.clip(u, 0, self.size[0] - 1), np.clip(v, 0, self.size[1] - 1)
        gid, typ = seg[v, u, 0], seg[v, u, 1]
        arm_pix = (typ == int(mujoco.mjtObj.mjOBJ_GEOM)) & (gid >= 0) & self.arm_g[np.clip(gid, 0, len(self.arm_g) - 1)]
        # depth buffer is the camera-axis distance (z-depth), as is `z`
        hidden = inside & arm_pix & (dep[v, u] < z - 0.002)
        hidden_ring = int((hidden & self.ring).sum())
        if self.ring_ok:                            # the outer border ring may be hidden (playing area, pieces and the board outline must stay visible)
            hidden = hidden & ~self.ring
        self.hidden_mask = hidden
        g = seg[:, :, 0]
        amask = (seg[:, :, 1] == int(mujoco.mjtObj.mjOBJ_GEOM)) & (g >= 0) & self.arm_g[np.clip(g, 0, len(self.arm_g) - 1)]
        margin = float("inf")
        if amask.any():
            import cv2
            dist = cv2.distanceTransform((~amask).astype(np.uint8), cv2.DIST_L2, 3)
            ins = inside.copy()
            ins[self.n_surface:] = False
            if self.ring_ok:
                ins &= ~self.ring
            margin = float(dist[v[ins], u[ins]].min()) if ins.any() else float("inf")
        return dict(hidden_points=int(hidden.sum()), hidden_ring=hidden_ring, n_points=int(len(self.pts)), margin_px=margin, arm_pixels=int(amask.sum()))


def place_camera_like(world, dst="view2", src="overhead", mode="mirror_x"):
    """Re-aim the spare scene camera `dst` as a copy of `src`: mode 'mirror_x' = reflected across the board's mid line (x -> -x about the board
    centre; the lens switches to the other side of the robot), 'rot180' = rotated 180 deg about the board centre (the camera of the opposite
    robot of a two-robot rig). Used to test the rule 'camera side follows the robot's fold side' and the second-camera rig without
    changing the scene builder. -> (eye, look) of the new camera."""
    m, d = world.m, world.d
    mujoco.mj_forward(m, d)
    sid, did = m.camera(src).id, m.camera(dst).id
    eye = d.cam_xpos[sid].copy()
    fwd = -d.cam_xmat[sid].reshape(3, 3)[:, 2]
    cx, cy = world.L.center
    if mode == "mirror_x":
        eye[0] = 2 * cx - eye[0]
        fwd[0] = -fwd[0]
    elif mode == "rot180":
        eye[0], eye[1] = 2 * cx - eye[0], 2 * cy - eye[1]
        fwd[0], fwd[1] = -fwd[0], -fwd[1]
    else:
        raise ValueError(mode)
    z = -fwd / np.linalg.norm(fwd)
    x = np.cross([0, 0, 1], z)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.stack([x, y, z], 1).flatten())
    m.cam_pos[did], m.cam_quat[did], m.cam_fovy[did] = eye, q, m.cam_fovy[sid]
    mujoco.mj_forward(m, d)
    return eye, eye + fwd


class UnionOcclusion:
    """Two cameras: a sample point counts as hidden only when it is hidden in BOTH ('every square visible to at least one camera')."""

    def __init__(self, a, b):
        self.a, self.b = a, b

    def measure(self, only=None):
        ra, rb = self.a.measure(only), self.b.measure(only)
        hid = int((self.a.hidden_mask & self.b.hidden_mask).sum())
        return dict(hidden_points=hid, hidden_a=ra["hidden_points"], hidden_b=rb["hidden_points"], margin_px=max(ra["margin_px"], rb["margin_px"]), arm_pixels=ra["arm_pixels"] + rb["arm_pixels"])
