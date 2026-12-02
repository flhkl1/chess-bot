"""BoardSurface: the measured board surface, replacing the flat-board assumption (docs/BOARD_SURFACE.md).

Frame: the PLANNER's scene frame (metres). That is the frame in which `Layout.board_top` is the plane height; a tilted
real board is already rotated flat into it by `Layout.scene_tilt` (nov21 mechanism, unchanged). The surface is the
RESIDUAL on top of that plane:

    z(x, y) = board_top + h(u, v),    (u, v) = board-local metres from the board centre (yaw undone, hinge NOT removed)
    h = sum_k c_k B_k(u/a, v/a)       a = 4 * square (half the playing area)

B_k: Legendre products P_i(u)P_j(v), i + j <= order, plus two hinge terms at the board's fold line v = 0
(ranks 4 | 5): a KINK |v| (ridge when c > 0, valley when c < 0) and a STEP sign(v). A flat board is c = 0.
`cov` (optional, same order as the basis) is the coefficient covariance of the estimate: `sigma_z(xy)`.

The in-plane lattice (hinge_gap, per-square offsets) stays in `Layout.square_xy`; `dxy` holds optional extra
per-square in-plane offsets (8x8x2, row-major a8..h1 as the Layout's (col,row)) for a measured lattice.
Pure numpy, hashable (frozen, tuples), so a Layout carrying one stays hashable."""
from __future__ import annotations

import json
from dataclasses import dataclass, replace

import numpy as np
from numpy.polynomial import legendre as _leg


def _rot2(deg):
    c, s = np.cos(np.deg2rad(deg)), np.sin(np.deg2rad(deg))
    return np.array([[c, -s], [s, c]])


def basis_terms(order: int):
    """[(kind, i, j)] in coefficient order: Legendre (i, j) with i + j <= order, then 'kink', 'step'."""
    t = [("leg", i, j) for i in range(order + 1) for j in range(order + 1 - i)]
    return t + [("kink", 0, 0), ("step", 0, 0)]


def _pl(n, x):
    return _leg.legval(x, [0] * n + [1])


def eval_basis(order, uv_norm, grad=False):
    """(N, K) basis at normalised board coordinates uv_norm (N, 2); with grad also d/du, d/dv (N, K) each (per normalised unit)."""
    uv = np.atleast_2d(np.asarray(uv_norm, float))
    u, v = uv[:, 0], uv[:, 1]
    T = basis_terms(order)
    B = np.empty((len(u), len(T)))
    Gu, Gv = np.zeros_like(B), np.zeros_like(B)
    for k, (kind, i, j) in enumerate(T):
        if kind == "leg":
            B[:, k] = _pl(i, u) * _pl(j, v)
            if grad:
                Gu[:, k] = _leg.legval(u, _leg.legder([0] * i + [1])) * _pl(j, v) if i else 0.0
                Gv[:, k] = _pl(i, u) * _leg.legval(v, _leg.legder([0] * j + [1])) if j else 0.0
        elif kind == "kink":
            B[:, k] = np.abs(v)
            Gv[:, k] = np.sign(v)
        else:
            B[:, k] = np.where(v > 0, 0.5, -0.5)
    return (B, Gu, Gv) if grad else B


@dataclass(frozen=True)
class BoardSurface:
    center: tuple = (0.0, 0.238)
    yaw_deg: float = 0.0
    square: float = 0.0309
    board_top: float = 0.0235
    order: int = 3
    coef: tuple = ()                 # () = flat; else len(basis_terms(order)) floats (metres)
    cov: tuple = ()                  # () = unknown; else flattened (K, K) coefficient covariance (m^2)
    dxy: tuple = ()                  # () = none; else 128 floats: per-square in-plane offset (m), see square index below
    hinge_gap: float = 0.0
    method: str = "flat"
    plane_sigma: float = 0.0         # m: 1-sigma of the plane OFFSET from the calibration the surface hangs on (touches, FK, hand-eye): added to sigma_z in quadrature
    tilt_sigma_deg: float = 0.0      # 1-sigma of the plane TILT (deg): adds (tilt * distance from the board centre) in quadrature

    # ---- construction -------------------------------------------------------------------------
    @staticmethod
    def from_layout(L, **kw) -> "BoardSurface":
        """Zero residual, the Layout's own plane: reproduces today's flat assumption exactly."""
        return BoardSurface(center=tuple(map(float, L.center)), yaw_deg=float(L.yaw_deg), square=float(L.square),
                            board_top=float(L.board_top), hinge_gap=float(L.hinge_gap), **kw)

    @property
    def nterms(self):
        return len(basis_terms(self.order))

    @property
    def is_flat(self) -> bool:
        return not any(self.coef) and not any(self.dxy)

    def with_coef(self, coef, cov=None, method="fit") -> "BoardSurface":
        return replace(self, coef=tuple(float(c) for c in coef), cov=() if cov is None else tuple(float(c) for c in np.asarray(cov).ravel()), method=method)

    # ---- geometry -----------------------------------------------------------------------------
    @property
    def half(self):
        return 4.0 * self.square

    def local(self, xy):
        """Board-local (u, v) metres (hinge shift undone) of world xy (N, 2)."""
        d = (np.atleast_2d(np.asarray(xy, float))[:, :2] - np.asarray(self.center)) @ _rot2(-self.yaw_deg).T       # = R(-yaw) d
        return d

    def _uvn(self, xy):
        return self.local(xy) / self.half

    def residual(self, xy):
        """h (m) above the plane at world xy; scalar for one point, array for many."""
        xy2 = np.atleast_2d(np.asarray(xy, float))
        if not self.coef:
            h = np.zeros(len(xy2))
        else:
            h = eval_basis(self.order, self._uvn(xy2)) @ np.asarray(self.coef)
        return float(h[0]) if np.ndim(xy) == 1 else h

    def height(self, xy):
        """Absolute surface z (scene frame, m)."""
        return self.board_top + self.residual(xy)

    def grad(self, xy):
        """(dz/dx, dz/dy) of the residual in the scene frame, (N, 2)."""
        xy2 = np.atleast_2d(np.asarray(xy, float))
        if not self.coef:
            return np.zeros((len(xy2), 2))
        _, Gu, Gv = eval_basis(self.order, self._uvn(xy2), grad=True)
        c = np.asarray(self.coef)
        gl = np.c_[Gu @ c, Gv @ c] / self.half               # d/d(u, v) metres
        return gl @ _rot2(-self.yaw_deg)                        # back to scene x, y

    def normal(self, xy):
        g = self.grad(xy)
        n = np.c_[-g, np.ones(len(g))]
        n = n / np.linalg.norm(n, axis=1, keepdims=True)
        return n[0] if np.ndim(xy) == 1 else n

    def tilt_deg(self, xy):
        n = np.atleast_2d(self.normal(xy))
        t = np.degrees(np.arccos(np.clip(n[:, 2], -1, 1)))
        return float(t[0]) if np.ndim(xy) == 1 else t

    def sigma_z(self, xy):
        """1-sigma height uncertainty (m) of the residual at xy; 0 when the covariance is unknown."""
        xy2 = np.atleast_2d(np.asarray(xy, float))
        if not self.cov:
            s = np.zeros(len(xy2))
        else:
            K = self.nterms
            B = eval_basis(self.order, self._uvn(xy2))
            s = np.sqrt(np.maximum(np.einsum("nk,kl,nl->n", B, np.asarray(self.cov).reshape(K, K), B), 0.0))
        if self.plane_sigma or self.tilt_sigma_deg:
            r = np.linalg.norm(self.local(xy2), axis=1)
            s = np.sqrt(s ** 2 + self.plane_sigma ** 2 + (np.tan(np.deg2rad(self.tilt_sigma_deg)) * r) ** 2)
        return float(s[0]) if np.ndim(xy) == 1 else s

    def max_height(self, xys):
        """Highest surface z under a set of xy points (e.g. a carry arc): the clearance reference."""
        xy2 = np.atleast_2d(np.asarray(xys, float))
        return float(np.max(self.height(xy2)))

    def top_max(self, n=17):
        """Highest surface z over the playing area (n x n grid) plus the 2-sigma bound if the covariance is known."""
        g = np.linspace(-self.half, self.half, n)
        U, V = np.meshgrid(g, g)
        xy = np.asarray(self.center) + np.c_[U.ravel(), V.ravel()] @ _rot2(self.yaw_deg).T
        return float(np.max(self.height(xy) + 2.0 * self.sigma_z(xy)))

    # ---- squares (names 'a1'..'h8'; (col,row) as Layout.square_xy) -----------------------------
    @staticmethod
    def _colrow(name):
        f, r = ord(name[0]) - ord("a"), int(name[1]) - 1
        return 7 - f, 7 - r

    def square_xy(self, name):
        col, row = self._colrow(name)
        l = np.array([(col - 3.5) * self.square, (row - 3.5) * self.square + np.sign(row - 3.5) * 0.5 * self.hinge_gap])
        if self.dxy:
            l = l + np.asarray(self.dxy).reshape(8, 8, 2)[col, row]
        return np.asarray(self.center, float) + _rot2(self.yaw_deg) @ l

    def square_xyz(self, name):
        xy = self.square_xy(name)
        return np.append(xy, self.height(xy))

    def square_normal(self, name):
        return self.normal(self.square_xy(name))

    def square_tilt_deg(self, name):
        return self.tilt_deg(self.square_xy(name))

    def square_sigma_z(self, name):
        return self.sigma_z(self.square_xy(name))

    # ---- persistence --------------------------------------------------------------------------
    def to_dict(self):
        return dict(version=1, frame="scene", center=list(self.center), yaw_deg=self.yaw_deg, square=self.square,
                    board_top=self.board_top, order=self.order, coef=list(self.coef), cov=list(self.cov), dxy=list(self.dxy),
                    hinge_gap=self.hinge_gap, method=self.method, plane_sigma=self.plane_sigma, tilt_sigma_deg=self.tilt_sigma_deg)

    @staticmethod
    def from_dict(d) -> "BoardSurface":
        return BoardSurface(center=tuple(d["center"]), yaw_deg=d["yaw_deg"], square=d["square"], board_top=d["board_top"], order=d.get("order", 3),
                            coef=tuple(d.get("coef", ())), cov=tuple(d.get("cov", ())), dxy=tuple(d.get("dxy", ())),
                            hinge_gap=d.get("hinge_gap", 0.0), method=d.get("method", "loaded"), plane_sigma=d.get("plane_sigma", 0.0), tilt_sigma_deg=d.get("tilt_sigma_deg", 0.0))

    def save(self, path):
        with open(path, "w") as f:
            json.dump(self.to_dict(), f, indent=1)

    @staticmethod
    def load(path) -> "BoardSurface":
        with open(path) as f:
            return BoardSurface.from_dict(json.load(f))


# ---- synthetic surfaces (sim ground truth) --------------------------------------------------------
def ridge_surface(L, kink_deg=1.5, step_mm=0.0, order=3) -> BoardSurface:
    """Folding board whose halves meet at an angle (ridge for kink_deg > 0): height rise = tan(kink) per metre away from the fold line."""
    k = np.tan(np.deg2rad(kink_deg)) * 4 * L.square                    # |v/a| coefficient (m at the board edge)
    c = np.zeros(len(basis_terms(order)))
    c[-2], c[-1] = k, step_mm * 1e-3
    return BoardSurface.from_layout(L, order=order).with_coef(c, method="synthetic-ridge")


def rollup_surface(L, bow_mm=3.0, twist_mm=1.5, edge_curl_mm=2.0, order=3, seed=None) -> BoardSurface:
    """Roll-up (vinyl) board: a cylindrical bow along the rank direction (centre `bow_mm` off the plane, ends curl), a twist, and a gentle edge curl.
    Heights are the peak residual (m) at the board edge / corner."""
    T = basis_terms(order)
    c = np.zeros(len(T))
    idx = {(i, j): k for k, (kind, i, j) in enumerate(T) if kind == "leg"}
    c[idx[(0, 2)]] = bow_mm * 1e-3 / 0.75                         # P2(v) = (3v^2-1)/2: edge value 1 -> coefficient
    c[idx[(1, 1)]] = twist_mm * 1e-3                              # u*v: corner value = twist
    c[idx[(3, 0)]] = edge_curl_mm * 1e-3
    if seed is not None:
        rng = np.random.default_rng(seed)
        c[[k for (kind, i, j), k in zip(T, range(len(T))) if kind == "leg" and i + j >= 2]] += rng.normal(0, 0.5e-3, sum(1 for kk, i, j in T if kk == "leg" and i + j >= 2))
    return BoardSurface.from_layout(L, order=order).with_coef(c, method="synthetic-rollup")


PLANE_SIGMA_M = 1.5e-3        # plane-calibration offset sigma added to sigma_z (docs/BOARD_SURFACE.md: sim coverage study, scripts/surface_ba_sim.py)
PLANE_TILT_SIGMA_DEG = 0.5


def fit_surface(base: BoardSurface, pts_xyz, weights=None, ridge=1e-6, order=None, plane_sigma=PLANE_SIGMA_M, tilt_sigma_deg=PLANE_TILT_SIGMA_DEG) -> BoardSurface:
    """Least-squares fit of the residual to measured surface points (N, 3) in the scene frame (regularised toward 0 in the higher Legendre orders),
    with the coefficient covariance from the weights (1/sigma^2)."""
    order = base.order if order is None else order
    base = replace(base, order=order, coef=(), cov=())
    P = np.asarray(pts_xyz, float)
    B = eval_basis(order, base._uvn(P[:, :2]))
    z = P[:, 2] - base.board_top
    w = np.ones(len(P)) if weights is None else np.asarray(weights, float)
    A = B.T @ (B * w[:, None]) + ridge * np.eye(B.shape[1])
    c = np.linalg.solve(A, B.T @ (w * z))
    from dataclasses import replace as _rep
    return _rep(base.with_coef(c, cov=np.linalg.inv(A), method="fit"), plane_sigma=plane_sigma, tilt_sigma_deg=tilt_sigma_deg)


class ReaderSurface:
    """Duck-typed surface in the READER's board frame (percep-model, read_view): square units, a1 corner at (0, 0), x along files (a->h), y along ranks (1->8),
    z up along the base-plane normal. z(xy), normal(xy), sigma_z(xy) with xy (N, 2) in square units (a square centre is (f + 0.5, r + 0.5)).
    Built by BoardSurface.to_reader_frame(); plain numpy, nothing else of ik_chess is needed to use it."""

    def __init__(self, surface: BoardSurface):
        self.s = surface
        a1, h1, a8 = (surface.square_xy(n) for n in ("a1", "h1", "a8"))
        self.fdir = (h1 - a1) / np.linalg.norm(h1 - a1)
        self.rdir = (a8 - a1) / np.linalg.norm(a8 - a1)
        self.origin = a1 - 0.5 * surface.square * (self.fdir + self.rdir)       # the a1 CORNER (outer corner of a1)

    def _world(self, xy):
        q = np.atleast_2d(np.asarray(xy, float))
        s = self.s
        y_m = q[:, 1] * s.square + np.where(q[:, 1] > 4.0, s.hinge_gap, 0.0)       # origin comes from a1, which already carries its half of the gap
        return self.origin + (q[:, :1] * s.square) * self.fdir + y_m[:, None] * self.rdir

    def z(self, xy):
        return self.s.residual(self._world(xy)) / self.s.square

    def sigma_z(self, xy):
        return self.s.sigma_z(self._world(xy)) / self.s.square

    def normal(self, xy):
        n = np.atleast_2d(self.s.normal(self._world(xy)))
        return np.c_[n[:, :2] @ self.fdir, n[:, :2] @ self.rdir, n[:, 2]]


def _to_reader_frame(self) -> ReaderSurface:
    return ReaderSurface(self)


BoardSurface.to_reader_frame = _to_reader_frame


def approach_tilt_deg(normal, rad_hat) -> float:
    """Signed approach tilt (deg, arm.Kin convention: '+' leans the approach axis away from the pan axis) at which the approach axis equals -normal.
    rad_hat: unit xy vector from the pan axis to the square."""
    n = np.asarray(normal, float)
    return float(np.degrees(np.arctan2(-(n[0] * rad_hat[0] + n[1] * rad_hat[1]), n[2])))


def order_tilts(tilts, pref_deg, dead_deg=1.0, max_tilt=None, align=False):
    """Candidate approach tilts for a square on a sloped surface: first the tilt that puts the approach axis along the surface normal (the grasp then closes on a piece whose axis is
    the gripper's; measured 2.4 deg of pawn tilt in the jaws on a 2.7 deg slope against 0.2 deg flat), then the standing candidates nearest it (stable). Within `dead_deg` of
    vertical the original order is kept exactly (flat boards: unchanged); `max_tilt` caps the aligned tilt at the planner's tilt limit. `align` (default OFF) inserts the exact normal tilt first:
    tried 2026-11-23 and it did NOT help (executed Nf3/d4/f4 on ridge + roll-up: 3 of 6 pass with it, 4 of 6 without; roll-up f4 passed without and failed with), so it is off."""
    if abs(pref_deg) < dead_deg:
        return tuple(tilts)
    rest = tuple(sorted(tilts, key=lambda t: abs(t - pref_deg)))
    if not align or (max_tilt is not None and abs(pref_deg) > max_tilt):
        return rest
    return (round(float(pref_deg), 1),) + rest
