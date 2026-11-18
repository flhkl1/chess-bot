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
            pts.append([c[0], c[1], L.board_top + 0.5 * 0.05 * L.piece_scale])         # mid piece height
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

    def __init__(self, world, cam="overhead", size=(960, 540), step=0.006):
        self.w, self.cam, self.size = world, cam, size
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
        kh = 0.075 * L.piece_scale
        half = 4 * L.square
        ix = np.abs(X.ravel()) <= half
        iy = np.abs(Y.ravel()) <= half
        inner = np.c_[X.ravel()[ix & iy] + c[0], Y.ravel()[ix & iy] + c[1]]
        for f in (0.5, 1.0):
            pts.append(np.c_[inner, np.full(len(inner), L.board_top + f * kh)])
        self.pts = np.vstack(pts)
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
        g = seg[:, :, 0]
        amask = (seg[:, :, 1] == int(mujoco.mjtObj.mjOBJ_GEOM)) & (g >= 0) & self.arm_g[np.clip(g, 0, len(self.arm_g) - 1)]
        margin = float("inf")
        if amask.any():
            import cv2
            dist = cv2.distanceTransform((~amask).astype(np.uint8), cv2.DIST_L2, 3)
            ins = inside.copy()
            ins[self.n_surface:] = False
            margin = float(dist[v[ins], u[ins]].min()) if ins.any() else float("inf")
        return dict(hidden_points=int(hidden.sum()), n_points=int(len(self.pts)), margin_px=margin, arm_pixels=int(amask.sum()))
