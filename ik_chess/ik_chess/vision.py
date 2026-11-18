"""Wrist-camera piece localisation (eye-in-hand) for the sim, and the overhead-camera occupancy detector.

WRIST: the planner hovers above the believed piece position and renders the wrist camera. The piece centre is found by
analysis-by-synthesis: for each hypothesised centre the piece's lathe silhouette (known type -> known profile) is
projected through the ESTIMATED camera pose (the true pose composed with a hand-eye error, `perturb`) and scored against
the piece-coloured pixel mask. No ground truth is read. The camera pose comes from the MuJoCo gripper body (the stock-URDF
chain of src/robot/wrist_cam.py would be wrong for the extended arm); `perturb` models an imperfect hand-eye calibration.
Piece YAW is not observable for the rotationally symmetric lathe pieces of the sim (the gripper picks its own heading), so
only x, y are estimated.

OVERHEAD: classical colour/brightness detector on the rendered overhead image, board located from board_model.json
(generated from the scene: SIM SHORTCUT, flagged). The learned square classifier of src/pieces needs a trained checkpoint
that is not in this repository, and was trained on real photos, so it is not used here."""
from __future__ import annotations

import cv2
import mujoco
import numpy as np

from .geometry import PIECE_SETS
from .pieces import profile_points


def cam_pose(world, cam_name):
    """(R 3x3 camera->world, t) of a MuJoCo camera (looks along -z, x right, y up)."""
    cid = world.m.camera(cam_name).id
    return world.d.cam_xmat[cid].reshape(3, 3).copy(), world.d.cam_xpos[cid].copy()


def perturb(R, t, rot_deg=0.0, trans_mm=0.0, rng=None):
    """Hand-eye error: rotate the camera by a random axis-angle of `rot_deg` and shift by `trans_mm` (camera frame)."""
    if rot_deg == 0 and trans_mm == 0:
        return R, t
    rng = rng or np.random.default_rng(0)
    ax = rng.normal(size=3)
    ax /= np.linalg.norm(ax)
    th = np.deg2rad(rot_deg) * rng.uniform(0.7, 1.0)
    K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    dR = np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K
    d = rng.normal(size=3)
    d = d / np.linalg.norm(d) * trans_mm * 1e-3 * rng.uniform(0.7, 1.0)
    return R @ dR, t + R @ d


def project(P, R, t, fovy_deg, size):
    """World points (N,3) -> pixels (N,2), depth (N,)."""
    W, H = size
    f = 0.5 * H / np.tan(np.deg2rad(fovy_deg) / 2)
    pc = (np.asarray(P, float) - t) @ R          # camera coordinates (R^T (P - t))
    z = -pc[:, 2]
    return np.stack([W / 2 + f * pc[:, 0] / z, H / 2 - f * pc[:, 1] / z], 1), z


def unproject_to_plane(px, R, t, fovy_deg, size, z_world):
    W, H = size
    f = 0.5 * H / np.tan(np.deg2rad(fovy_deg) / 2)
    d_c = np.array([(px[0] - W / 2) / f, -(px[1] - H / 2) / f, -1.0])
    d = R @ d_c
    s = (z_world - t[2]) / d[2]
    return t + s * d


def piece_mask(img, white: bool):
    """Pixels coloured like a piece of this colour (shaded white ~ grey/white and unsaturated, black ~ very dark)."""
    im = img.astype(np.int16)
    mx, mn = im.max(2), im.min(2)
    if white:
        return ((mn > 60) & ((mx - mn) < 0.14 * mx)).astype(np.uint8)      # neutral (low chroma), not too dark
    return (mx < 58).astype(np.uint8)


class WristLocator:
    def __init__(self, world, k=0, rot_deg=0.0, trans_mm=0.0, seed=0, size=(640, 360)):
        self.w, self.k, self.size = world, k, size
        self.rng = np.random.default_rng(seed)
        self.rot_deg, self.trans_mm = rot_deg, trans_mm
        self.cam = f"r{k}_wrist"
        self.fovy = float(world.m.camera(self.cam).fovy[0])
        self.r = mujoco.Renderer(world.m, size[1], size[0])
        # the hand-eye error is a property of the calibration: fixed for the whole run
        R0 = np.eye(3)
        self._err = perturb(R0, np.zeros(3), rot_deg, trans_mm, self.rng)
        self.last = {}

    def _estimated_pose(self):
        R, t = cam_pose(self.w, self.cam)
        dR, dt = self._err
        return R @ dR, t + R @ dt

    def _hull_points(self, typ, white_scale_set, c_xy, zb):
        pts = profile_points(typ, self.w.L.piece_scale, self.w.L.piece_set)
        zs = np.linspace(0, pts[-1][0], 9)
        rs = np.interp(zs, [p[0] for p in pts], [p[1] for p in pts])
        a = np.linspace(0, 2 * np.pi, 14, endpoint=False)
        P = [[c_xy[0] + r * np.cos(aa), c_xy[1] + r * np.sin(aa), zb + z] for z, r in zip(zs, rs) for aa in a]
        return np.array(P)

    def locate(self, typ_name: str, white: bool, guess_xy, search=0.016):
        """typ_name: 'pawn'...; -> (xy estimate (2,), score). Renders the wrist camera NOW."""
        w = self.w
        self.r.update_scene(w.d, camera=self.cam)
        img = self.r.render()
        mask = piece_mask(img, white)
        R, t = self._estimated_pose()
        zb = w.L.board_top
        base = self._hull_points(typ_name, None, np.zeros(2), zb)
        g = np.asarray(guess_xy, float)
        best = (-1e9, g)
        W, H = self.size
        k5 = np.ones((7, 7), np.uint8)

        def score(c):
            P = base + np.array([c[0], c[1], 0.0])
            px, z = project(P, R, t, self.fovy, self.size)
            if (z < 0.02).any():
                return -1e9
            hull = cv2.convexHull(px.astype(np.float32)).astype(np.int32)
            poly = np.zeros((H, W), np.uint8)
            cv2.fillConvexPoly(poly, hull, 1)
            a = float(poly.sum())
            if a < 20:
                return -1e9
            inside = float((poly & mask).sum())
            unexpl = float(((cv2.dilate(poly, k5) - poly) * mask).sum())    # piece pixels hugging the hull: unexplained
            hole = a - inside
            return (inside - 1.5 * hole - 0.7 * unexpl) / a - 0.25 * np.linalg.norm(c - g) / w.L.square   # weak prior: stay near the square

        for step, half in ((0.0025, search), (0.0008, 0.0035)):
            c0 = best[1] if step < 0.002 else g
            xs = np.arange(-half, half + 1e-9, step)
            for dx in xs:
                for dy in xs:
                    c = c0 + np.array([dx, dy])
                    s = score(c)
                    if s > best[0]:
                        best = (s, c)
        self.last = dict(img=img, mask=mask, score=best[0])
        return best[1], best[0]


class Refiner:
    """refiner(motion, name, believed_xy, typ=None) -> (xy estimate, score): one WristLocator per robot."""
    TYP = {"K": "king", "Q": "queen", "R": "rook", "B": "bishop", "N": "knight", "P": "pawn"}

    def __init__(self, world, rot_deg=0.0, trans_mm=0.0, seed=0):
        self.w = world
        self.loc = [WristLocator(world, k, rot_deg, trans_mm, seed + k) for k in range(world.nrob)]
        self.rot_deg, self.trans_mm = rot_deg, trans_mm

    def __call__(self, mo, name, c_xy, typ=None):
        typ = typ or self.TYP[self.w.typ[name]]
        est, sc = self.loc[mo.k].locate(typ, bool(self.w.white[name]), c_xy)
        return est, sc
