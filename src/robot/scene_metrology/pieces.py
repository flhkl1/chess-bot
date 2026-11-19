"""Piece metrology: heights, radius profiles, crown, knight head, with uncertainty, from silhouettes in calibrated views.

Three estimators, compared in the bench:
  A  single-view vertical-axis metrology on the board plane: base contact point = the square centre on the plane, top point = the
     last piece pixel along the image of the vertical axis; height from the projection of the axis. Biased by the cap: the far
     edge of a top face of radius r_cap is seen as height + r_cap * tan(view elevation).
  B  two-view: the two elevations differ, so (height, r_cap) are solved from the two A heights (h_v = h + r_cap tan a_v).
  M  joint silhouette fit (analysis by synthesis): one lathe profile per piece TYPE (13..17 radius nodes + height), shared by all
     instances of the type and both colours, silhouette = union over all 32 pieces (so occlusion between pieces needs no depth
     order), per-piece centre offsets as nuisance parameters, weak shape prior, robust to partial masks. Uncertainty from the
     Gauss-Newton covariance, later calibrated against ground truth in the bench.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import cv2
import numpy as np
from scipy.optimize import least_squares

from .lathe import FastCam, draw_head, draw_piece, piece_bbox

import os
PRIOR_W = float(os.environ.get("METRO_PRIOR_W", 0.8))        # weights of the shape prior and the smoothness term (px-equivalent per mm)
SMOOTH_W = float(os.environ.get("METRO_SMOOTH_W", 0.6))
DZ = 5.0
ZG = np.arange(0.0, 130.01, DZ)                  # radius nodes at fixed absolute heights (decoupled from the height parameter)
NODES = len(ZG)
U = np.linspace(0, 1, 17)                          # normalised knots of the generic shape prior
LETTERS = "KQRBNP"
# generic Staunton prior r/h at U (weak: only regularises the parts no camera sees); not any particular set
_PRIOR_KEYS = {
    "K": [.22, .21, .18, .15, .12, .11, .10, .11, .13, .14, .12, .10, .12, .13, .10, .07, .03],
    "Q": [.22, .21, .18, .15, .12, .10, .09, .10, .12, .13, .12, .10, .12, .13, .10, .06, .02],
    "R": [.25, .24, .22, .18, .15, .14, .14, .14, .15, .17, .18, .18, .18, .19, .19, .19, .19],
    "B": [.22, .21, .18, .14, .11, .09, .08, .09, .11, .12, .12, .10, .09, .08, .06, .04, .02],
    "N": [.24, .24, .21, .18, .16, .15, .14, .13, .12, .11, .10, .09, .08, .07, .06, .04, .02],        # knight BODY (the head is a separate box)
    "P": [.25, .24, .20, .15, .11, .09, .09, .11, .14, .15, .13, .10, .08, .06, .04, .02, .01],
}
PRIOR = {k: np.array(v) for k, v in _PRIOR_KEYS.items()}
H_BOUNDS = (15.0, 150.0)
R_BOUNDS = (0.8, 33.0)


def profile_zr(h, r):
    """(z, r) polyline of a piece: radius nodes on the fixed grid below the height h, plus the top node at h (radius interpolated)."""
    r = np.asarray(r, float)
    k = int(np.searchsorted(ZG, h - 0.5))              # nodes strictly below the top (>= 0.5 mm under it)
    k = max(k, 2)
    rt = np.interp(h, ZG, r)
    return np.r_[ZG[:k], h], np.r_[r[:k], rt]


def prior_r(letter, h):
    return np.interp(np.minimum(ZG / max(h, 1.0), 1.0), U, PRIOR[letter]) * h


@dataclass
class Piece:
    name: str
    letter: str
    white: bool
    square: str
    c0: np.ndarray                 # nominal centre (mm), on the board plane


N_RAY = 40
S_MAX = 260
_TH = np.linspace(0, 2 * np.pi, N_RAY, endpoint=False)
_DIR = np.stack([np.cos(_TH), np.sin(_TH)], 1)
_STEPS = np.arange(0, S_MAX, 1.0, dtype=np.float32)
GAP_TOL = 6                                     # px of background that end an OBSERVED ray (see ray_extents)
Z_ORIGIN = 6.0                                  # mm: the ray origin of a piece is its axis point this high above the base


_FAN = np.deg2rad(np.linspace(-10, 10, 17))


def piece_dirs(cam, c_xy, z0):
    """Uniform rays plus a fine fan around the image of the vertical axis (thin tops such as a king's cross are only seen there)."""
    p, _ = cam.project(np.array([[c_xy[0], c_xy[1], z0 + Z_ORIGIN], [c_xy[0], c_xy[1], z0 + 120.0]]))
    d = p[1] - p[0]
    a0 = np.arctan2(d[1], d[0])
    fan = a0 + _FAN
    return np.concatenate([_DIR, np.stack([np.cos(fan), np.sin(fan)], 1)], 0)


def ray_extents(img_f, origin, dirs=None, valid_floor=127.5, gap_tol=1):
    """Distance (px, sub-pixel) from `origin` along N_RAY rays to the first crossing of 127.5 in the (anti-aliased) image."""
    dirs = _DIR if dirs is None else dirs
    n = len(dirs)
    pts = origin[None, None, :] + _STEPS[None, :, None] * dirs[:, None, :]
    mx = pts[..., 0].astype(np.float32)
    my = pts[..., 1].astype(np.float32)
    v = cv2.remap(img_f, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=0)
    below = v < valid_floor
    if gap_tol > 1:                                          # observed masks: a gap shorter than gap_tol px (collar shading, thin neck) does not end the piece
        run = np.lib.stride_tricks.sliding_window_view(below, gap_tol, axis=1).all(-1)
        k = np.where(run.any(1), run.argmax(1), S_MAX - 1)
    else:
        k = np.where(below.any(1), below.argmax(1), S_MAX - 1)
    k = np.maximum(k, 1)
    r = np.arange(n)
    v0, v1 = v[r, k - 1], v[r, k]
    frac = np.clip((v0 - valid_floor) / np.maximum(v0 - v1, 1e-3), 0, 1)
    return (k - 1) + frac


def sdt(binary_u8):
    """Signed distance (px) to the boundary of a binary mask: > 0 outside, < 0 inside. For an anti-aliased canvas (0..255) the
    partially covered pixels carry the sub-pixel boundary position (0.5 - coverage), so the field is continuous in the shape."""
    v = binary_u8
    if v.dtype == np.uint8 and v.max() > 1:
        d_any = cv2.distanceTransform((v == 0).astype(np.uint8), cv2.DIST_L2, 5)
        d_in = cv2.distanceTransform((v >= 254).astype(np.uint8), cv2.DIST_L2, 5)
        part = 0.5 - v.astype(np.float32) / 255.0
        return np.where(v == 0, d_any, np.where(v >= 254, -(d_in - 0.5) , part)).astype(np.float32)
    fg = (v > 0).astype(np.uint8)
    d_out = cv2.distanceTransform(1 - fg, cv2.DIST_L2, 5)
    d_in = cv2.distanceTransform(fg, cv2.DIST_L2, 5)
    return np.where(fg > 0, -(d_in - 0.5), d_out - 0.5).astype(np.float32)


def sample(img, pts):
    """Bilinear samples of an HxW float32 image at (N,2) pixel positions (x, y)."""
    return cv2.remap(img, pts[:, 0].astype(np.float32).reshape(1, -1), pts[:, 1].astype(np.float32).reshape(1, -1), cv2.INTER_LINEAR,
                     borderMode=cv2.BORDER_REPLICATE).ravel()


@dataclass
class Layer:
    """One (view, colour) pair: the observed piece mask of that colour and the pixels that count (not the other colour, in the ROI)."""
    cam: FastCam
    colour: str                    # 'w' | 'b'
    obs: np.ndarray                # float32 HxW in {0, 1}
    care: np.ndarray               # float32 HxW
    idx: list = field(default_factory=list)     # indices of the pieces drawn in this layer
    ext: dict = field(default_factory=dict)     # piece index -> (origin, observed ray extents, weights)
    sdt_obs: np.ndarray = None
    targets: list = None                        # pieces whose rays are fitted in this layer (default: all of idx)

    def prepare(self, pieces, z0, square=None):
        o = cv2.GaussianBlur((self.obs * 255).astype(np.float32), (0, 0), 0.7)
        self.sdt_obs = sdt((self.obs > 0.5).astype(np.uint8))
        H, W = self.obs.shape
        for i in (self.targets if self.targets is not None else self.idx):
            c = pieces[i].c0
            org, z = self.cam.project(np.array([[c[0], c[1], z0 + Z_ORIGIN]]))
            org = org[0]
            if z[0] < 1 or not (2 <= org[0] < W - 2 and 2 <= org[1] < H - 2) or o[int(round(org[1])), int(round(org[0]))] < 127:
                continue
            dirs = piece_dirs(self.cam, c, z0)
            e = ray_extents(o, org, dirs, gap_tol=GAP_TOL)
            # the end pixel of a ray must be background we care about (not the other colour, not the ROI border)
            end = org[None, :] + (e + 2.0)[:, None] * dirs
            ex = np.clip(np.round(end[:, 0]).astype(int), 0, W - 1)
            ey = np.clip(np.round(end[:, 1]).astype(int), 0, H - 1)
            w = (self.care[ey, ex] > 0).astype(np.float64) * (e < S_MAX - 3)
            if square:                                             # rays that run into a neighbour (beyond one square-sized envelope) say nothing about this piece
                env = np.zeros(self.obs.shape, np.uint8)
                draw_piece(env, self.cam, c[0], c[1], z0, [0.0, 145.0], [0.5 * square + 5.0] * 2)
                w = w * (e <= ray_extents(env.astype(np.float32), org, dirs) + 2.0)
            # rays that never leave the observed mask (merged blobs) are unusable, as are ones that end in the ROI border
            self.ext[i] = (org, e, w, dirs)


def crop_cam(cam: FastCam, box, shift=(0.0, 0.0)):
    """Camera of the crop `box`; `shift` = per-view self-calibration of the principal point (pixels): a small camera rotation error moves
    the whole image by the same amount, which the fit estimates from the pieces (calibration error of +-0.5 deg is ~ 10 px)."""
    c = FastCam.__new__(FastCam)
    c.__dict__.update(cam.__dict__)
    c.cx, c.cy = cam.cx - box[0] + shift[0], cam.cy - box[1] + shift[1]
    c.size = (box[2] - box[0], box[3] - box[1])
    return c


class Fit:
    def __init__(self, pieces: list[Piece], layers: list[Layer], z0: float, square=None):
        self.pieces, self.layers, self.z0, self.square = pieces, layers, z0, square or 40.0
        self.types = {t: [i for i, p in enumerate(pieces) if p.letter == t] for t in LETTERS}
        self.params = {}                                   # letter -> (h, r[NODES])
        self.off = np.zeros((len(pieces), 2))
        self.phi = np.zeros(len(pieces))                    # knight head headings (rad)
        self.head = np.array([20.0, 7.0, 25.0, 50.0])       # knight head box [length, half-width, z0, z1] (mm)
        self.use_head = True
        self.self_cal = True
        self.fit_plane = False
        self.z0_shift = 0.0
        self.grid_init = True
        self.shift = {}                                      # view name -> (dx, dy) pixels
        for L in layers:
            self.shift.setdefault(getattr(L, "view", L.cam.name), np.zeros(2))
        self._phi_done = set()
        self.phi_sigma = {}
        self.off_sigma, self.off_rms, self.off_valid = {}, {}, {}
        for L in layers:
            L.prepare(pieces, z0, square)

    # ---------------------------------------------------------------- rendering (in a crop around the pieces being fitted)
    def _box(self, layer, ids, pad=28):
        W, H = layer.cam.size
        x0, y0, x1, y1 = W, H, 0, 0
        for i in ids:
            c = self.pieces[i].c0[:2] + self.off[i]
            b = piece_bbox(layer.cam, c[0], c[1], self.z0, 145.0, 0.5 * self.square + 8.0, pad=pad)
            x0, y0, x1, y1 = min(x0, b[0]), min(y0, b[1]), max(x1, b[2]), max(y1, b[3])
        return (x0, y0, x1, y1)

    def _ctx(self, layer, ids):
        """Crop context for fitting `ids` in this layer: crop camera, observed SDT, ray data shifted into the crop, base canvas of the others."""
        box = self._box(layer, ids)
        cam = crop_cam(layer.cam, box, self.shift[getattr(layer, "view", layer.cam.name)])
        sd = np.ascontiguousarray(layer.sdt_obs[box[1]:box[3], box[0]:box[2]])
        sh = np.array([box[0], box[1]], float)
        ext = {i: (layer.ext[i][0] - sh, layer.ext[i][1], layer.ext[i][2], layer.ext[i][3]) for i in ids if i in layer.ext}
        base = np.zeros(sd.shape, np.uint8)
        for i in layer.idx:
            if i in ids:
                continue
            h, r = self.params[self.pieces[i].letter]
            self._draw(base, cam, i, h, r)
        return dict(cam=cam, sd=sd, ext=ext, base=base)

    def _draw(self, canvas, cam, i, h, r):
        p = self.pieces[i]
        c = p.c0[:2] + self.off[i]
        zs, rs = profile_zr(h, r)
        ok = draw_piece(canvas, cam, c[0], c[1], self.z0, zs, rs)
        if p.letter == "N" and self.use_head:
            draw_head(canvas, cam, c[0], c[1], self.z0, self.phi[i], self.head[0], self.head[1], self.head[2], min(self.head[3], h), )
        return ok

    @staticmethod
    def _ray_res(ctx, canvas, ids):
        """Chamfer-style residuals along fixed rays: (a) signed distance of the model silhouette at each observed boundary point,
        (b) signed distance of the observed silhouette at each model boundary point (both continuous in the parameters)."""
        ids = [i for i in ids if i in ctx["ext"]]
        if not ids:
            return []
        sd_model = sdt(canvas)
        cf = canvas.astype(np.float32)
        P_obs, P_mod, W, DE = [], [], [], []
        for i in ids:
            org, e_obs, w, dirs = ctx["ext"][i]
            e_mod = ray_extents(cf, org, dirs)
            P_obs.append(org[None, :] + e_obs[:, None] * dirs)
            P_mod.append(org[None, :] + e_mod[:, None] * dirs)
            W.append(w)
            DE.append(np.clip(e_mod - e_obs, -8.0, 8.0))
        P_obs, P_mod, W, DE = np.concatenate(P_obs), np.concatenate(P_mod), np.concatenate(W), np.concatenate(DE)
        return [sample(sd_model, P_obs) * W, sample(ctx["sd"], P_mod) * W, DE * W]

    # ---------------------------------------------------------------- type step: profile (h, r) of one letter
    def fit_type(self, t, x0, iters=12, prior_w=None, smooth_w=None, verbose=False, eval_only=False):
        prior_w = PRIOR_W if prior_w is None else prior_w
        smooth_w = SMOOTH_W if smooth_w is None else smooth_w
        ids = self.types[t]
        stuff = []
        for L in self.layers:
            mine = [i for i in ids if i in L.idx and i in L.ext]
            if mine:
                stuff.append((mine, self._ctx(L, mine)))
        lo = np.r_[H_BOUNDS[0], np.full(NODES, R_BOUNDS[0])]
        hi = np.r_[H_BOUNDS[1], np.full(NODES, R_BOUNDS[1])]
        if t == "N":                                                       # + knight head box [length, half-width, z0, z1]
            lo, hi = np.r_[lo, 3.0, 2.0, 0.0, 10.0], np.r_[hi, 55.0, 22.0, 110.0, 140.0]
            if len(x0) == 1 + NODES:
                x0 = np.r_[x0, self.head]

        def res(x):
            h, r = x[0], x[1:1 + NODES]
            if t == "N":
                self.head = np.asarray(x[1 + NODES:], float)
            out = []
            for mine, ctx in stuff:
                cv = ctx["base"].copy()
                for i in mine:
                    self._draw(cv, ctx["cam"], i, h, r)
                out += self._ray_res(ctx, cv, mine)
            m = (ZG < h - 0.5).astype(float)                                   # nodes below the top (fixed-length residuals)
            out.append(prior_w * m * (r - prior_r(t, h)) / 2.0)               # weak shape prior (mm)
            out.append(smooth_w * m[2:] * np.diff(r, 2))
            out.append(0.3 * (1 - m) * (r - np.interp(h, ZG, r)))             # nodes above the top follow the top radius (unobserved)
            return np.concatenate(out)

        def jac(x):
            f0 = res(x)
            J = np.empty((len(f0), len(x)))
            for k in range(len(x)):
                d = 0.3 if k else 0.5
                y = x.copy()
                y[k] += d
                J[:, k] = (res(y) - f0) / d
            return J

        x0 = np.clip(x0, lo + 1e-6, hi - 1e-6)
        if eval_only:                                           # robust cost of one parameter vector (soft-L1, f = 1.5 px)
            f = res(x0)
            return float(np.sum(2 * 1.5 ** 2 * (np.sqrt(1 + (f / 1.5) ** 2) - 1)))
        sol = least_squares(res, x0, jac=jac, bounds=(lo, hi), method="trf", max_nfev=iters, x_scale=np.r_[3.0, np.full(NODES, 1.0)] if t != "N" else np.r_[3.0, np.full(NODES, 1.0), 3.0, 1.5, 3.0, 3.0],
                            loss="soft_l1", f_scale=1.5, xtol=1e-10, ftol=1e-10, gtol=1e-10)
        if t == "N":
            self.head = sol.x[1 + NODES:].copy()
        return sol.x, sol, res, jac

    # ---------------------------------------------------------------- piece step: centre offsets
    def fit_offsets(self, i, prior_sigma=4.0, iters=8, bound=9.0):
        h, r = self.params[self.pieces[i].letter]
        is_n = self.pieces[i].letter == "N"
        stuff = [self._ctx(L, [i]) for L in self.layers if i in L.ext]
        if not stuff:
            return
        npar = 3 if is_n else 2

        def res(o):
            self.off[i] = o[:2]
            if is_n:
                self.phi[i] = o[2]
            out = []
            for ctx in stuff:
                cv = ctx["base"].copy()
                self._draw(cv, ctx["cam"], i, h, r)
                out += self._ray_res(ctx, cv, [i])
            out.append(3.0 * o[:2] / prior_sigma)
            return np.concatenate(out)

        def jac(o):
            f0 = res(o)
            J = np.empty((len(f0), npar))
            for k in range(npar):
                y = o.copy()
                d = 0.25 if k < 2 else 0.05
                y[k] += d
                J[:, k] = (res(y) - f0) / d
            return J

        o0 = np.r_[self.off[i], self.phi[i]][:npar]
        if is_n and i not in self._phi_done:                              # the heading is unknown: multi-start over 8 headings
            best = min(range(8), key=lambda k: float(np.sum(res(np.r_[self.off[i], k * np.pi / 4]) ** 2)))
            o0 = np.r_[self.off[i], best * np.pi / 4]
            self._phi_done.add(i)
        bnd = (np.r_[-bound, -bound, -10 * np.pi][:npar], np.r_[bound, bound, 10 * np.pi][:npar])
        sol = least_squares(res, o0, method="trf", x_scale=np.r_[1.0, 1.0, 0.2][:npar], max_nfev=iters, loss="soft_l1", f_scale=2.0, bounds=bnd, jac=jac)
        self.off[i] = sol.x[:2]
        try:                                                              # Gauss-Newton sigma of the offset, residual rms, valid-ray fraction (for locate_pieces)
            Jf = jac(sol.x)
            cov = np.linalg.inv(Jf.T @ Jf + 1e-6 * np.eye(npar))
            fin = res(sol.x)
            self.off_sigma[i] = (float(np.sqrt(cov[0, 0])), float(np.sqrt(cov[1, 1])))
            self.off_rms[i] = float(np.sqrt(np.mean(fin[:-2] ** 2)))
            self.off_valid[i] = float(np.mean([ctx["ext"][i][2].mean() for ctx in stuff if i in ctx["ext"]]))
        except np.linalg.LinAlgError:
            pass
        if is_n:
            self.phi[i] = sol.x[2]
            J = jac(sol.x)
            try:
                cov = np.linalg.inv(J.T @ J + 1e-6 * np.eye(3))
                self.phi_sigma[i] = float(np.sqrt(cov[2, 2]))
            except np.linalg.LinAlgError:
                self.phi_sigma[i] = 1.0

    # ---------------------------------------------------------------- per-view self-calibration
    def fit_shifts(self, iters=8, prior_px=12.0):
        views = list(self.shift)
        stuff = []
        for L in self.layers:
            ids = [i for i in L.idx if i in L.ext]
            if ids:
                stuff.append((getattr(L, "view", L.cam.name), L, ids))
        if not stuff or len(views) < 1:
            return

        def res(x):
            for k, v in enumerate(views):
                self.shift[v] = x[2 * k:2 * k + 2]
            out = []
            for v, L, ids in stuff:
                ctx = self._ctx(L, ids)
                ctx["base"] = np.zeros_like(ctx["base"])
                cv = ctx["base"]
                for i in L.idx:
                    h, r = self.params[self.pieces[i].letter]
                    self._draw(cv, ctx["cam"], i, h, r)
                out += self._ray_res(ctx, cv, ids)
            out.append(3.0 * x / prior_px)
            return np.concatenate(out)

        def jac(x):
            f0 = res(x)
            J = np.empty((len(f0), len(x)))
            for k in range(len(x)):
                y = x.copy()
                y[k] += 0.7
                J[:, k] = (res(y) - f0) / 0.7
            return J

        x0 = np.concatenate([self.shift[v] for v in views])
        sol = least_squares(res, x0, jac=jac, method="trf", max_nfev=iters, loss="soft_l1", f_scale=1.5, bounds=(-25, 25), x_scale=2.0)
        res(sol.x)

    def init_type(self, t, h_guess=None):
        """Coarse search for the start of a type's fit: robust cost of the generic Staunton prior shape over a grid of heights and radius scales (the
        silhouette-based height of a single view is wrecked by merged neighbours, so it is only used to centre the grid)."""
        best = (np.inf, None)
        for h in np.arange(25.0, 131.0, 6.0):
            for sc in (0.75, 1.0, 1.35):
                r = np.clip(prior_r(t, h) * sc, R_BOUNDS[0] + 0.1, R_BOUNDS[1] - 0.1)
                c = self.fit_type(t, np.r_[h, r], eval_only=True)
                if c < best[0]:
                    best = (c, (h, r))
        return best[1]

    # ---------------------------------------------------------------- board plane height from the pieces' own bases
    def fit_z0(self, iters=6, prior_mm=3.0):
        """The bases of 32 pieces in two views pin the plane they stand on: one parameter dz (board plane height correction), used when the wall
        measurement of #35's thickness is unavailable (wall the colour of the table)."""
        base = self.z0
        stuff = [(L, [i for i in L.idx if i in L.ext]) for L in self.layers]
        stuff = [(L, ids) for L, ids in stuff if ids]
        if not stuff:
            return 0.0

        def res(x):
            self.z0 = base + x[0]
            out = []
            for L, ids in stuff:
                ctx = self._ctx(L, ids)
                cv = np.zeros_like(ctx["base"])
                for i in L.idx:
                    h, r = self.params[self.pieces[i].letter]
                    self._draw(cv, ctx["cam"], i, h, r)
                out += self._ray_res(ctx, cv, ids)
            out.append(np.array([3.0 * x[0] / prior_mm]))
            return np.concatenate(out)

        def jac(x):
            f0 = res(x)
            y = x + 0.5
            return ((res(y) - f0) / 0.5)[:, None]

        sol = least_squares(res, np.zeros(1), jac=jac, method="trf", max_nfev=iters, loss="soft_l1", f_scale=1.5, bounds=(-10, 10), x_scale=2.0)
        self.z0 = base + float(sol.x[0])
        return float(sol.x[0])

    # ---------------------------------------------------------------- driver
    def run(self, h_init: dict, outer=3, verbose=False):
        for t in LETTERS:
            if self.types[t]:
                self.params[t] = (h_init[t], prior_r(t, h_init[t]))
        if self.grid_init:                                    # coarse model-based start, types in order of height so that tall neighbours are already roughly right
            for t in "KQBNRP":
                if self.types[t]:
                    self.params[t] = self.init_type(t)
                    if verbose:
                        print(f"  init {t}: h {self.params[t][0]:.0f}")
        for it in range(outer):
            for i in range(len(self.pieces)):
                self.fit_offsets(i)
            for t in LETTERS:
                if not self.types[t]:
                    continue
                h, r = self.params[t]
                x, sol, _, _ = self.fit_type(t, np.r_[h, r], iters=60)
                self.params[t] = (float(x[0]), np.asarray(x[1:1 + NODES]))
                if verbose:
                    print(f"  it{it} {t}: h {x[0]:.1f}  cost {sol.cost:.1f}")
            if self.self_cal:
                self.fit_shifts()
                if self.fit_plane:
                    self.z0_shift = self.fit_z0()
                if verbose:
                    print("  shifts px", {v: np.round(s_, 1).tolist() for v, s_ in self.shift.items()})
        return self.params

    def add_layer(self, L):
        L.prepare(self.pieces, self.z0, self.square)
        self.layers.append(L)
        self.shift.setdefault(getattr(L, "view", L.cam.name), np.zeros(2))

    def refine(self, types, outer=2, verbose=False):
        """More sweeps on the given types only (after layers were added, e.g. wrist close-ups of K, Q, R)."""
        for it in range(outer):
            for t in types:
                for i in self.types[t]:
                    self.fit_offsets(i)
                h, r = self.params[t]
                x0 = np.r_[h, r] if t != "N" else np.r_[h, r, self.head]
                x, sol, _, _ = self.fit_type(t, x0, iters=40)
                self.params[t] = (float(x[0]), np.asarray(x[1:1 + NODES]))
                if verbose:
                    print(f"  refine{it} {t}: h {x[0]:.1f}  cost {sol.cost:.1f}")
            if self.self_cal:
                self.fit_shifts(iters=5)

    def covariance(self, t, lam=1e-3):
        """Gauss-Newton parameter covariance (unit residual variance) of one type's (h, r nodes), others fixed."""
        h, r = self.params[t]
        x0 = np.r_[h, r] if t != "N" else np.r_[h, r, self.head]
        x, sol, res, jac = self.fit_type(t, x0, iters=1)
        J = jac(x0)
        A = J.T @ J + lam * np.eye(J.shape[1])
        return np.linalg.inv(A)


# ------------------------------------------------------------------------------ baselines A and B
def axis_top_height(layer_obs, cam: FastCam, c_xy, z0, hmax=140.0, z_start=4.0):
    """Method A for one piece in one view: height of the last piece pixel along the image of the vertical axis. The scan starts `z_start` mm above
    the believed base plane (inside the piece even if the plane is a few mm off). None if that pixel is not piece."""
    pa, _ = cam.project(np.array([[c_xy[0], c_xy[1], z0 + z_start]]))
    pb, _ = cam.project(np.array([[c_xy[0], c_xy[1], z0 + hmax]]))
    pa, pb = pa[0], pb[0]
    L = np.linalg.norm(pb - pa)
    if L < 5:
        return None
    n = int(L * 2)
    ts = np.linspace(0, 1, n)
    pts = pa[None] + ts[:, None] * (pb - pa)[None]
    H, W = layer_obs.shape
    ui = np.clip(np.round(pts[:, 0]).astype(int), 0, W - 1)
    vi = np.clip(np.round(pts[:, 1]).astype(int), 0, H - 1)
    on = layer_obs[vi, ui] > 0.5
    if not on[:6].any():
        return None
    gap, last = 0, 0
    for j in range(n):
        if on[j]:
            last, gap = j, 0
        else:
            gap += 1
            if gap > 6:                                    # 3 px of background ends the piece
                break
    tgt = ts[last] * L
    lo, hi = z_start, hmax
    for _ in range(30):                                    # perspective: invert the projected distance by bisection on the height
        mid = 0.5 * (lo + hi)
        pm, _ = cam.project(np.array([[c_xy[0], c_xy[1], z0 + mid]]))
        if np.linalg.norm(pm[0] - pa) < tgt:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def two_view_height(hA1, a1_deg, hA2, a2_deg):
    """Method B: h_v = h + r_cap tan(a_v) -> (h, r_cap)."""
    t1, t2 = np.tan(np.radians(a1_deg)), np.tan(np.radians(a2_deg))
    if abs(t1 - t2) < 0.15:
        return None
    rc = (hA1 - hA2) / (t1 - t2)
    return hA1 - rc * t1, rc
