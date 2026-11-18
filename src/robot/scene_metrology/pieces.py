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

from .lathe import FastCam, draw_piece, piece_bbox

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
    "N": [.24, .24, .21, .18, .17, .18, .20, .22, .21, .20, .19, .18, .16, .14, .11, .08, .05],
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
Z_ORIGIN = 6.0                                  # mm: the ray origin of a piece is its axis point this high above the base


_FAN = np.deg2rad(np.linspace(-10, 10, 17))


def piece_dirs(cam, c_xy, z0):
    """Uniform rays plus a fine fan around the image of the vertical axis (thin tops such as a king's cross are only seen there)."""
    p, _ = cam.project(np.array([[c_xy[0], c_xy[1], z0 + Z_ORIGIN], [c_xy[0], c_xy[1], z0 + 120.0]]))
    d = p[1] - p[0]
    a0 = np.arctan2(d[1], d[0])
    fan = a0 + _FAN
    return np.concatenate([_DIR, np.stack([np.cos(fan), np.sin(fan)], 1)], 0)


def ray_extents(img_f, origin, dirs=None, valid_floor=127.5):
    """Distance (px, sub-pixel) from `origin` along N_RAY rays to the first crossing of 127.5 in the (anti-aliased) image."""
    dirs = _DIR if dirs is None else dirs
    n = len(dirs)
    pts = origin[None, None, :] + _STEPS[None, :, None] * dirs[:, None, :]
    mx = pts[..., 0].astype(np.float32)
    my = pts[..., 1].astype(np.float32)
    v = cv2.remap(img_f, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=0)
    below = v < valid_floor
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
            e = ray_extents(o, org, dirs)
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


def crop_cam(cam: FastCam, box):
    c = FastCam.__new__(FastCam)
    c.__dict__.update(cam.__dict__)
    c.cx, c.cy = cam.cx - box[0], cam.cy - box[1]
    c.size = (box[2] - box[0], box[3] - box[1])
    return c


class Fit:
    def __init__(self, pieces: list[Piece], layers: list[Layer], z0: float, square=None):
        self.pieces, self.layers, self.z0, self.square = pieces, layers, z0, square or 40.0
        self.types = {t: [i for i, p in enumerate(pieces) if p.letter == t] for t in LETTERS}
        self.params = {}                                   # letter -> (h, r[NODES])
        self.off = np.zeros((len(pieces), 2))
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
        cam = crop_cam(layer.cam, box)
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
        return draw_piece(canvas, cam, c[0], c[1], self.z0, zs, rs)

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
    def fit_type(self, t, x0, iters=12, prior_w=0.8, smooth_w=0.6, verbose=False):
        ids = self.types[t]
        stuff = []
        for L in self.layers:
            mine = [i for i in ids if i in L.idx and i in L.ext]
            if mine:
                stuff.append((mine, self._ctx(L, mine)))
        lo = np.r_[H_BOUNDS[0], np.full(NODES, R_BOUNDS[0])]
        hi = np.r_[H_BOUNDS[1], np.full(NODES, R_BOUNDS[1])]

        def res(x):
            h, r = x[0], x[1:]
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
        sol = least_squares(res, x0, jac=jac, bounds=(lo, hi), method="trf", max_nfev=iters, x_scale=np.r_[3.0, np.full(NODES, 1.0)],
                            loss="soft_l1", f_scale=1.5, xtol=1e-10, ftol=1e-10, gtol=1e-10)
        return sol.x, sol, res, jac

    # ---------------------------------------------------------------- piece step: centre offsets
    def fit_offsets(self, i, prior_sigma=4.0, iters=8):
        h, r = self.params[self.pieces[i].letter]
        stuff = [self._ctx(L, [i]) for L in self.layers if i in L.ext]
        if not stuff:
            return
        off0 = self.off[i].copy()

        def res(o):
            self.off[i] = o
            out = []
            for ctx in stuff:
                cv = ctx["base"].copy()
                self._draw(cv, ctx["cam"], i, h, r)
                out += self._ray_res(ctx, cv, [i])
            out.append(3.0 * o / prior_sigma)
            return np.concatenate(out)

        def jac(o):
            f0 = res(o)
            J = np.empty((len(f0), 2))
            for k in range(2):
                y = o.copy()
                y[k] += 0.25
                J[:, k] = (res(y) - f0) / 0.25
            return J

        sol = least_squares(res, off0, method="trf", x_scale=1.0, max_nfev=iters, loss="soft_l1", f_scale=2.0, bounds=(-9, 9), jac=jac)
        self.off[i] = sol.x

    # ---------------------------------------------------------------- driver
    def run(self, h_init: dict, outer=3, verbose=False):
        for t in LETTERS:
            if self.types[t]:
                self.params[t] = (h_init[t], prior_r(t, h_init[t]))
        for it in range(outer):
            for i in range(len(self.pieces)):
                self.fit_offsets(i)
            for t in LETTERS:
                if not self.types[t]:
                    continue
                h, r = self.params[t]
                x, sol, _, _ = self.fit_type(t, np.r_[h, r], iters=60)
                self.params[t] = (float(x[0]), np.asarray(x[1:]))
                if verbose:
                    print(f"  it{it} {t}: h {x[0]:.1f}  cost {sol.cost:.1f}")
        return self.params

    def covariance(self, t, lam=1e-3):
        """Gauss-Newton parameter covariance (unit residual variance) of one type's (h, r nodes), others fixed."""
        h, r = self.params[t]
        x, sol, res, jac = self.fit_type(t, np.r_[h, r], iters=1)
        J = jac(np.r_[h, r])
        A = J.T @ J + lam * np.eye(J.shape[1])
        return np.linalg.inv(A)


# ------------------------------------------------------------------------------ baselines A and B
def axis_top_height(layer_obs, cam: FastCam, c_xy, z0, hmax=140.0):
    """Method A for one piece in one view: height of the last piece pixel along the image of the vertical axis. None if the axis
    pixel at the base is not piece."""
    base = np.array([c_xy[0], c_xy[1], z0])
    p0, _ = cam.project(base[None])
    p1, _ = cam.project((base + [0, 0, hmax])[None])
    p0, p1 = p0[0], p1[0]
    L = np.linalg.norm(p1 - p0)
    if L < 5:
        return None
    n = int(L * 2)
    ts = np.linspace(0, 1, n)
    pts = p0[None] + ts[:, None] * (p1 - p0)[None]
    H, W = layer_obs.shape
    ui = np.clip(np.round(pts[:, 0]).astype(int), 0, W - 1)
    vi = np.clip(np.round(pts[:, 1]).astype(int), 0, H - 1)
    on = layer_obs[vi, ui] > 0.5
    # the base pixel is at the contact point: allow a short gap (the first pixels on a low base may hit the shadowed edge)
    start = np.flatnonzero(on[:max(8, n // 40)])
    if len(start) == 0:
        return None
    k = start[0]
    gap = 0
    last = k
    for j in range(k, n):
        if on[j]:
            last = j
            gap = 0
        else:
            gap += 1
            if gap > 6:                                    # 3 px of background ends the piece
                break
    # t is not linear in height (perspective): invert by bisection on the projected position
    tgt = ts[last] * L
    lo, hi = 0.0, hmax
    for _ in range(30):
        mid = 0.5 * (lo + hi)
        pm, _ = cam.project((base + [0, 0, mid])[None])
        if np.linalg.norm(pm[0] - p0) < tgt:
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
