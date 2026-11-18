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
