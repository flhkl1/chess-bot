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

import os

import cv2
import mujoco
import numpy as np
from scipy.spatial import cKDTree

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


BG_T = 9.0            # CIELab distance from the empty-board colour cloud of the square's class above which a pixel is "not board"
SHADOW_K = (1.0, 0.8, 0.65, 0.55)
PIECE_K = 3.5            # a non-board pixel is this piece if within PIECE_K robust standard deviations of its core colour (CIELab, per axis)
PIECE_SD_MIN = np.array([4.0, 2.0, 2.0], np.float32)
PIECE_L_FRAC = 0.22
AUTO_COVERAGE = 0.10     # 'auto' keeps the colour rule when it marks at least this fraction of the footprint area around the believed position


def _lab(img):
    return cv2.cvtColor(img.astype(np.float32) / 255.0, cv2.COLOR_RGB2LAB)


def board_plane_xy(R, t, fovy, size, z):
    """World (x, y) of the board-plane point seen by every pixel (H, W, 2) and a validity mask (the ray hits the plane in front of the camera)."""
    W, H = size
    f = 0.5 * H / np.tan(np.deg2rad(fovy) / 2)
    u, v = np.meshgrid(np.arange(W) + 0.5, np.arange(H) + 0.5)
    d_c = np.stack([(u - W / 2) / f, -(v - H / 2) / f, -np.ones_like(u)], -1)
    d = d_c @ R.T
    zz = z(t[:2][None, :] * np.ones(u.shape + (1,))) if callable(z) else z       # z may be a surface height function of xy (BoardSurface): iterate the ray-surface intersection
    for _ in range(4 if callable(z) else 1):
        with np.errstate(divide="ignore", invalid="ignore"):
            s = (zz - t[2]) / d[..., 2]
        ok = np.isfinite(s) & (s > 0)
        xy = t[:2] + s[..., None] * d[..., :2]
        if callable(z):
            zz = z(np.where(ok[..., None], xy, t[:2]))
    return xy, ok


def fill_small_holes(mask, max_area):
    """Fill the holes of a 0/1 mask that do not touch the image border and are smaller than max_area px (a specular glare on the top face of a dark piece seen from above
    leaves a hole in the colour mask; the footprint score then punishes the correct hull as 'hole')."""
    inv = (1 - mask).astype(np.uint8)
    n, lab, stats, _ = cv2.connectedComponentsWithStats(inv, connectivity=4)
    out = mask.copy()
    H, W = mask.shape
    for i in range(1, n):
        x, y, w_, h_, a = stats[i]
        if a < max_area and x > 0 and y > 0 and x + w_ < W and y + h_ < H:
            out[lab == i] = 1
    return out


class BoardBackground:
    """Segmentation against the EXPECTED BACKGROUND per square instead of a global colour threshold (issue #105).
    Calibration (once per view): the colours of the empty board, per square class (light / dark), as a cloud of CIELab samples taken from
    an empty-board render of the board model at the hover pose (what a calibration photo of the empty board gives; the pieces are parked away
    in a private copy of the state, ground truth is not read for the decision itself). Per frame: every pixel is projected through the ESTIMATED
    camera pose onto the board plane, which gives its square and class; it is background if its colour is within BG_T of that class's cloud
    (near a square edge: of either class). Everything else inside the playing area is "not board" = piece (or its shadow). The target
    piece's own colour is then taken from the core of its predicted footprint at the believed position, so any piece colour works."""

    def __init__(self, loc):
        self.loc = loc

    def _classes(self, R, t):
        w, L = self.loc.w, self.loc.w.L
        xy, ok = board_plane_xy(R, t, self.loc.fovy, self.loc.size, L.board_top if L.surface is None else (lambda P: L.surface.height(P.reshape(-1, 2)).reshape(P.shape[:-1])))
        th = np.deg2rad(L.yaw_deg)
        c, s_ = np.cos(-th), np.sin(-th)
        d = xy - np.asarray(L.center)
        lx, ly = c * d[..., 0] - s_ * d[..., 1], s_ * d[..., 0] + c * d[..., 1]
        fx, fy = lx / L.square + 4, ly / L.square + 4
        col, row = np.floor(fx).astype(int), np.floor(fy).astype(int)
        inside = ok & (col >= 0) & (col < 8) & (row >= 0) & (row < 8)
        light = ((7 - col) + (7 - row)) % 2 == 1
        edge = np.minimum(np.abs(fx - np.round(fx)), np.abs(fy - np.round(fy))) * L.square < 0.0025       # within 2.5 mm of a square edge
        return inside, light, edge

    def _empty_render(self):
        loc, w = self.loc, self.loc.w
        d2 = mujoco.MjData(w.m)
        d2.qpos[:] = w.d.qpos
        for n in w.names:
            d2.qpos[w.qadr[n] + 2] = -5.0
        mujoco.mj_forward(w.m, d2)
        loc.r.update_scene(d2, camera=loc.cam)
        return loc.r.render().copy()

    def background(self, R, t):
        """-> (inside, nonboard) boolean images for the current view (call BEFORE rendering anything else with loc.r)."""
        loc = self.loc
        inside, light, edge = self._classes(R, t)
        ref_rgb = self._empty_render().astype(np.float32)
        rng = np.random.default_rng(0)
        trees = []
        for cls in (False, True):
            m = inside & ~edge & (light == cls)
            rgb = ref_rgb[m]
            if len(rgb) < 200:
                return inside, None
            lab0 = _lab(rgb[None])[0]
            dm = np.linalg.norm(lab0 - np.median(lab0, axis=0), axis=1)
            rgb = rgb[dm <= np.percentile(dm, 80)]          # the arm and its shadow also cover board pixels of the reference: keep the dominant board colours only
            if len(rgb) > 3000:
                rgb = rgb[rng.choice(len(rgb), 3000, replace=False)]
            # the shadows of the pieces and of the arm are part of the expected background: the same colours at 80 / 65 / 55 % brightness
            trees.append(cKDTree(np.concatenate([_lab(np.clip(rgb * k, 0, 255)[None])[0] for k in SHADOW_K])))
        return inside, (trees, light, edge)

    def nonboard(self, img, inside, bg):
        trees, light, edge = bg
        lab = _lab(img)
        dist = np.full(img.shape[:2], np.inf, np.float32)
        for cls in (False, True):
            sel = inside & (light == cls)
            dist[sel] = trees[int(cls)].query(lab[sel])[0]
        sel = inside & edge
        if sel.any():
            dist[sel] = np.minimum(trees[0].query(lab[sel])[0], trees[1].query(lab[sel])[0])
        return inside & (dist > BG_T), lab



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
        self.fill_holes = False        # issue #112: fill enclosed holes of the piece mask (glare on a dark piece's top face); off unless a caller turns it on
        self.bgm = BoardBackground(self)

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
        R, t = self._estimated_pose()
        MODE = os.environ.get("VISION_MASK", "auto")          # auto: colour rule when it explains the target's footprint, else the board model | bg | legacy
        self.r.update_scene(w.d, camera=self.cam)
        img = self.r.render().copy()
        mask = piece_mask(img, white)
        g = np.asarray(guess_xy, float)
        zb = w.L.top_at(g)
        base = self._hull_points(typ_name, None, np.zeros(2), zb)
        best = (-1e9, g)
        W, H = self.size
        k5 = np.ones((7, 7), np.uint8)
        core_fp, roi = None, None
        px0, z0 = project(base + np.array([g[0], g[1], 0.0]), R, t, self.fovy, self.size)
        if (z0 > 0.02).all():
            core_fp = np.zeros((H, W), np.uint8)
            cv2.fillConvexPoly(core_fp, cv2.convexHull(px0.astype(np.float32)).astype(np.int32), 1)
            core_fp = cv2.erode(core_fp, np.ones((9, 9), np.uint8)).astype(bool)
            roi = np.zeros((H, W), np.uint8)                   # the footprint hull at the believed position and at +-search around it
            for dx, dy in ((0, 0), (search, 0), (-search, 0), (0, search), (0, -search)):
                pxs, zs = project(base + np.array([g[0] + dx, g[1] + dy, 0.0]), R, t, self.fovy, self.size)
                if (zs > 0.02).all():
                    cv2.fillConvexPoly(roi, cv2.convexHull(pxs.astype(np.float32)).astype(np.int32), 1)
            roi = roi.astype(bool)
        use_bg = MODE == "bg" or (MODE == "auto" and (roi is None or mask[roi].mean() < AUTO_COVERAGE))
        if use_bg and core_fp is not None:
            inside, bg = self.bgm.background(R, t)             # renders the empty-board reference (shares self.r; img is a copy)
            if bg is not None:
                nb, lab = self.bgm.nonboard(img, inside, bg)
                core = core_fp & nb
                if core.sum() >= 40:
                    ct = np.median(lab[core], axis=0)
                    self._dbg = dict(nb=nb.copy(), ct=ct, core=core.copy())
                    sd = np.maximum(1.4826 * np.median(np.abs(lab[core] - ct), axis=0), PIECE_SD_MIN)       # the piece's own colour spread (robust)
                    sd[0] = max(sd[0], PIECE_L_FRAC * ct[0])        # glossy light pieces shade over a wide L range, ebony over a narrow one
                    mask = (nb & (np.linalg.norm((lab - ct) / sd, axis=-1) < PIECE_K)).astype(np.uint8)
                    mask |= piece_mask(img, white) * (~inside).astype(np.uint8)         # outside the playing area keep the colour rule
                    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))

        if self.fill_holes:
            foot_a = cv2.contourArea(cv2.convexHull(px0.astype(np.float32))) if (z0 > 0.02).all() else 4000.0
            mask = fill_small_holes(mask, 0.4 * foot_a)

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


class OracleLook:
    """ORACLE wrist look (#478; tests the closed-loop LOGIC, NOT perception). refiner(motion, name, believed_xy) -> (xy estimate, score).
    A wrist camera measures the piece RELATIVE to the gripper, so the planner's estimate is  plan_tip_xy + (true_piece_xy - actual_tip_xy)  = the true piece position shifted by the arm's own tracking /
    calibration error at the hover; the planner then shifts the descent onto it exactly as Motion.pick does for the real WristLocator (the arm error cancels, the camera error stays).
    Camera error: Gaussian noise of `sigma_mm` per axis. Default 3.5 mm per axis (5 mm radial rms) = the real wrist-look error after the group correction ("every square reads within ~5 mm" and the wrist
    scatter of 5-9 mm between poses: docs/DEC3.md on jack/long-arm-bringup, #454 row 10); override with IK_WRIST_LOOK_SIGMA_MM. PiecePose's own measured error (Yuan, #9) is NOT used: no number was available."""

    def __init__(self, world, sigma_mm=None, seed=0):
        import os
        self.w = world
        self.sigma = float(os.environ.get("IK_WRIST_LOOK_SIGMA_MM", 3.5) if sigma_mm is None else sigma_mm) / 1000.0
        self.rng = np.random.default_rng(seed)
        self.log = []

    def __call__(self, mo, name, c_xy, typ=None):
        s = mo.srv
        tip_plan = s._fk_tcp(s.q_cmd)[:2]
        tip_act = s._fk_tcp(s.q() + s.calib_off)[:2]                   # the physical joints (calibration residual included) -> where the tip really is
        truth = self.w.pos(name)[:2]
        est = tip_plan + (truth - tip_act) + self.rng.normal(0.0, self.sigma, 2)
        self.log.append(dict(name=name, arm_err_mm=float(np.linalg.norm(tip_plan - tip_act) * 1000), est_err_mm=float(np.linalg.norm(est - truth) * 1000)))
        return est, 1.0
