"""Board geometry in the robot frame from two calibrated cameras (issue #35).

Input : per camera K, dist, T_robot<-cam and the 4 playing-area corner pixels (a1, h1, h8, a8) of one snapshot.
Output: BoardModel (board_model.json): corners, square size, top-surface height, normal, yaw, uncertainty.

Frame ("robot_base"): Kripner's world frame, mm, arm base at the origin, +Y toward the board, table z = 0, z up.
Square convention: a1 is the corner at file a / rank 1. files_dir = unit a1->h1, ranks_dir = unit a1->a8.
The square centre lies ON the playing surface (z = top_surface_z_mm); the piece base sits at that height.

Model: a flat square of side S (the 8x8 playing area), centre c, yaw, optional tilt. Fit = least squares of the
reprojection error of the 4 corners in every available view, so S (hence square size) and z are free parameters.
  * two views            : free x, y, z, yaw, S (+ tilt if fit_tilt)           (16 observations)
  * one view (fallback)  : z (and tilt) fixed from calibration / board thickness; free x, y, yaw, S (8 observations)
Only numpy and json are needed at import; cv2 is imported lazily (undistortion, PnP).
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field

import numpy as np

CORNERS = ("a1", "h1", "h8", "a8")
LOCAL = np.array([[-.5, -.5], [.5, -.5], [.5, .5], [-.5, .5]])  # corner order in the board frame, unit = S


# ----------------------------------------------------------------------------------------------- cameras
@dataclass
class Camera:
    """Pinhole + cv2 distortion. T_rc maps camera coordinates to robot coordinates (4x4, mm)."""
    name: str
    K: np.ndarray
    dist: np.ndarray
    T_rc: np.ndarray
    sigma_px: float = 1.0  # expected corner error of the detector in this view (pixels)

    def __post_init__(self):
        self.K = np.asarray(self.K, float)
        self.dist = np.asarray(self.dist, float).ravel()
        self.T_rc = np.asarray(self.T_rc, float)

    @property
    def center(self):
        return self.T_rc[:3, 3]

    def normalized(self, uv):
        """Pixels -> undistorted normalized coordinates (N,2)."""
        import cv2
        uv = np.asarray(uv, np.float64).reshape(-1, 1, 2)
        return cv2.undistortPoints(uv, self.K, self.dist).reshape(-1, 2)

    def rays(self, uv):
        """Unit ray directions in the robot frame (N,3); origin = self.center."""
        xy = self.normalized(uv)
        d = np.c_[xy, np.ones(len(xy))] @ self.T_rc[:3, :3].T
        return d / np.linalg.norm(d, axis=1, keepdims=True)

    def project(self, X, distort=True):
        """Robot-frame points (N,3) -> pixels (N,2)."""
        R, t = self.T_rc[:3, :3], self.T_rc[:3, 3]
        Xc = (np.asarray(X, float) - t) @ R
        xy = Xc[:, :2] / Xc[:, 2:3]
        if not distort:
            return xy * np.diag(self.K)[:2] + self.K[:2, 2]
        import cv2
        return cv2.projectPoints(np.asarray(X, float).reshape(-1, 1, 3), cv2.Rodrigues(R.T)[0], -R.T @ t,
                                 self.K, self.dist)[0].reshape(-1, 2)

    @property
    def f(self):
        return 0.5 * (self.K[0, 0] + self.K[1, 1])

    def to_dict(self):
        return {"name": self.name, "K": self.K.tolist(), "dist": self.dist.tolist(), "T_rc": self.T_rc.tolist(),
                "sigma_px": self.sigma_px}

    @staticmethod
    def from_dict(d):
        return Camera(d["name"], d["K"], d["dist"], d["T_rc"], d.get("sigma_px", 1.0))


# ----------------------------------------------------------------------------------------------- extrinsics
def rigid_fit(A, B):
    """Kabsch: 4x4 T with B ~ T @ A (3D points, rows). Used to tie a ChArUco board frame to the robot frame from
    touched corners (>= 3 non-collinear points)."""
    A, B = np.asarray(A, float), np.asarray(B, float)
    ca, cb = A.mean(0), B.mean(0)
    U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
    D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, cb - R @ ca
    return T


def camera_pose_from_points(K, dist, pts_robot, pts_px):
    """T_robot<-cam by PnP from >= 6 robot-frame points (e.g. ChArUco corners mapped through rigid_fit, or table
    markers touched by the arm) and their pixels. Returns (T_rc, rms_px). Needs non-coplanar points OR a coplanar
    set spread over the view (cv2 IPPE-free iterative PnP is used with a coplanar-safe initialisation)."""
    import cv2
    P = np.asarray(pts_robot, np.float64)
    p = np.asarray(pts_px, np.float64)
    flags = cv2.SOLVEPNP_ITERATIVE
    coplanar = np.linalg.svd(P - P.mean(0), compute_uv=False)[-1] < 1e-6 * max(1.0, np.ptp(P))
    ok, rv, tv = cv2.solvePnP(P, p, np.asarray(K, float), np.asarray(dist, float), flags=cv2.SOLVEPNP_IPPE if coplanar else flags)
    ok, rv, tv = cv2.solvePnP(P, p, np.asarray(K, float), np.asarray(dist, float), rv, tv, True, cv2.SOLVEPNP_ITERATIVE)
    R = cv2.Rodrigues(rv)[0]
    T_cr = np.eye(4)
    T_cr[:3, :3], T_cr[:3, 3] = R, tv.ravel()
    proj = cv2.projectPoints(P, rv, tv, np.asarray(K, float), np.asarray(dist, float))[0].reshape(-1, 2)
    return np.linalg.inv(T_cr), float(np.sqrt(np.mean(np.sum((proj - p) ** 2, 1))))


# ----------------------------------------------------------------------------------------------- the model
def _rot(yaw, tx, ty):
    cz, sz, cx, sx, cy, sy = np.cos(yaw), np.sin(yaw), np.cos(tx), np.sin(tx), np.cos(ty), np.sin(ty)
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    return Rz @ Rx @ Ry


def corners_from_params(p):
    """p = [cx, cy, cz, yaw, tx, ty, S] -> (4,3) corners a1,h1,h8,a8 in the robot frame."""
    loc = np.c_[LOCAL * p[6], np.zeros(4)]
    return loc @ _rot(*p[3:6]).T + p[:3]


def _residuals(p, obs, zprior=None):
    """obs: list of (Camera, normalized pts (4,2), weight). Residual in pixels / sigma. zprior = (z_mm, sigma_mm)
    adds a soft prior on the top-surface height (e.g. measured board thickness +- 2 mm)."""
    X = corners_from_params(p)
    out = []
    if zprior is not None:
        out.append(np.array([(p[2] - zprior[0]) / zprior[1]]))
    for cam, xy, w in obs:
        R, t = cam.T_rc[:3, :3], cam.T_rc[:3, 3]
        Xc = (X - t) @ R
        pr = Xc[:, :2] / Xc[:, 2:3]
        out.append(((pr - xy) * cam.f * w).ravel())
    return np.concatenate(out)


def _solve(obs, p0, free, iters=60, zprior=None):
    """Levenberg-Marquardt over the parameters in `free` (indices into p). Returns p, cov (free x free, in sigma
    units, i.e. (J^T J)^-1), final cost."""
    p = np.array(p0, float)
    free = list(free)
    lam = 1e-3
    scale = np.array([1, 1, 1, 0.01, 0.01, 0.01, 1.0])  # numeric step per parameter
    h = scale * 1e-4

    def jac(p):
        r0 = _residuals(p, obs, zprior)
        J = np.zeros((len(r0), len(free)))
        for k, i in enumerate(free):
            q = p.copy()
            q[i] += h[i]
            qm = p.copy()
            qm[i] -= h[i]
            J[:, k] = (_residuals(q, obs, zprior) - _residuals(qm, obs, zprior)) / (2 * h[i])
        return r0, J

    r, J = jac(p)
    cost = r @ r
    for _ in range(iters):
        A = J.T @ J
        g = J.T @ r
        while True:
            try:
                dp = np.linalg.solve(A + lam * np.diag(np.diag(A) + 1e-9), -g)
            except np.linalg.LinAlgError:
                lam *= 10
                continue
            q = p.copy()
            q[free] += dp
            rq = _residuals(q, obs, zprior)
            cq = rq @ rq
            if cq < cost:
                p, cost, lam = q, cq, max(lam / 5, 1e-9)
                break
            lam *= 5
            if lam > 1e8:
                break
        r, J = jac(p)
        if lam > 1e8 or np.linalg.norm(dp) < 1e-7:
            break
    cov = np.linalg.pinv(J.T @ J)
    return p, cov, float(r @ r), J


def _init_from_view(cam, xy, z, ):
    """Ray-plane (z = const) intersection of the 4 corner rays -> square estimate p0 (tilt 0)."""
    d = np.c_[xy, np.ones(4)] @ cam.T_rc[:3, :3].T
    s = (z - cam.center[2]) / d[:, 2]
    X = cam.center + d * s[:, None]
    c = X.mean(0)
    e = 0.5 * ((X[1] - X[0]) + (X[2] - X[3]))
    f = 0.5 * ((X[3] - X[0]) + (X[2] - X[1]))
    yaw = np.arctan2(*(0.5 * (e + np.array([f[1], -f[0], 0])))[[1, 0]])
    S = 0.5 * (np.linalg.norm(e) + np.linalg.norm(f))
    return np.array([c[0], c[1], z, yaw, 0, 0, S])


def _wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


@dataclass
class BoardModel:
    corners_mm: dict
    corner_sigma_mm: dict
    square_mm: float
    top_surface_z_mm: float
    normal: list
    yaw_deg: float
    center_mm: list
    files_dir: list
    ranks_dir: list
    views_used: list
    reproj_rms_px: dict
    method: str
    square_sigma_mm: float = 0.0
    yaw_sigma_deg: float = 0.0
    z_sigma_mm: float = 0.0
    border_mm: float | None = None
    thickness_mm: float | None = None
    version: int = 1
    frame: str = "robot_base"
    notes: dict = field(default_factory=dict)

    @property
    def playing_area_mm(self):
        return 8 * self.square_mm

    @property
    def origin_mm(self):
        return self.corners_mm["a1"]

    def square_center(self, name, z_above=0.0):
        """Centre of a square ('e4') on the playing surface, plus z_above mm along the board normal."""
        f, r = "abcdefgh".index(name[0]), int(name[1]) - 1
        o = np.array(self.corners_mm["a1"], float)
        c = o + (f + .5) * self.square_mm * np.array(self.files_dir) + (r + .5) * self.square_mm * np.array(self.ranks_dir)
        return c + z_above * np.array(self.normal)

    def to_dict(self):
        d = {k: getattr(self, k) for k in (
            "version", "frame", "corners_mm", "corner_sigma_mm", "square_mm", "square_sigma_mm", "playing_area_mm",
            "top_surface_z_mm", "z_sigma_mm", "normal", "yaw_deg", "yaw_sigma_deg", "center_mm", "origin_mm",
            "files_dir", "ranks_dir", "border_mm", "thickness_mm", "views_used", "reproj_rms_px", "method", "notes")}
        return json.loads(json.dumps(d, default=lambda o: o.tolist() if hasattr(o, "tolist") else float(o)))

    def save(self, path):
        with open(path, "w") as f:
            json.dump(self.to_dict(), f, indent=1)


def load_board_model(path_or_dict) -> BoardModel:
    d = path_or_dict if isinstance(path_or_dict, dict) else json.load(open(path_or_dict))
    keys = BoardModel.__dataclass_fields__
    return BoardModel(**{k: v for k, v in d.items() if k in keys and k not in ("playing_area_mm", "origin_mm")})


def _make_model(p, cov, free, obs, views, method, border_mm, thickness_mm):
    X = corners_from_params(p)
    # propagate parameter covariance (in sigma units; residuals were weighted by 1/sigma_px) to the corners
    Jc = np.zeros((12, len(free)))
    for k, i in enumerate(free):
        h = 1e-4 * (0.01 if i in (3, 4, 5) else 1.0)
        q, qm = p.copy(), p.copy()
        q[i] += h
        qm[i] -= h
        Jc[:, k] = ((corners_from_params(q) - corners_from_params(qm)) / (2 * h)).ravel()
    Cc = Jc @ cov @ Jc.T
    sig = np.sqrt(np.clip(np.diag(Cc), 0, None)).reshape(4, 3)
    R = _rot(*p[3:6])
    n = R[:, 2] * (1 if R[2, 2] > 0 else -1)
    fd = (X[1] - X[0]) / np.linalg.norm(X[1] - X[0])
    rd = (X[3] - X[0]) / np.linalg.norm(X[3] - X[0])
    S = p[6]
    j = {i: k for k, i in enumerate(free)}
    ss = float(np.sqrt(cov[j[6], j[6]]) / 8) if 6 in j else 0.0
    ys = float(np.degrees(np.sqrt(cov[j[3], j[3]]))) if 3 in j else 0.0
    zs = float(np.sqrt(cov[j[2], j[2]])) if 2 in j else 0.0
    rms = {}
    for cam, xy, w in obs:
        r = _residuals(p, [(cam, xy, 1.0)]).reshape(4, 2)
        rms[cam.name] = float(np.sqrt(np.mean(np.sum(r ** 2, 1))))
    return BoardModel(
        corners_mm={c: X[i].tolist() for i, c in enumerate(CORNERS)},
        corner_sigma_mm={c: sig[i].tolist() for i, c in enumerate(CORNERS)},
        square_mm=float(S / 8), top_surface_z_mm=float(p[2]), normal=n.tolist(),
        yaw_deg=float(np.degrees(np.arctan2(fd[1], fd[0]))), center_mm=p[:3].tolist(),
        files_dir=fd.tolist(), ranks_dir=rd.tolist(), views_used=views, reproj_rms_px=rms, method=method,
        square_sigma_mm=ss, yaw_sigma_deg=ys, z_sigma_mm=zs, border_mm=border_mm, thickness_mm=thickness_mm)


# ----------------------------------------------------------------------------------------------- public API
def fit_board(views, z_prior_mm=None, z_sigma_mm=None, tilt_prior=(0.0, 0.0), fit_tilt=False, border_mm=None, thickness_mm=None):
    """views: list of (Camera, corners_px (4,2) in order a1,h1,h8,a8). One view -> single-view fallback.

    z_prior_mm: top-surface height used when only one view is usable (REQUIRED then; = board thickness if the
    board lies on the table z = 0). In the two-view fit it is only the starting value.
    z_sigma_mm: if given with two views, z_prior_mm becomes a soft prior of that sigma instead of a free start; with
    a measured board thickness (+- 1-2 mm) this makes the two-view fit robust to inconsistent camera extrinsics.
    fit_tilt: also fit the 2 tilt angles (needs two good views; the board then need not lie flat).
    Sigma of each corner (sigma_px per camera) is propagated through the fit covariance; this covers detector noise
    only, not calibration error (see RESULTS.md for that)."""
    obs, names = [], []
    for cam, uv in views:
        if uv is None:
            continue
        uv = np.asarray(uv, float)
        if uv.shape != (4, 2) or not np.all(np.isfinite(uv)):
            continue
        obs.append((cam, cam.normalized(uv), 1.0 / cam.sigma_px))
        names.append(cam.name)
    if not obs:
        raise ValueError("no usable view")
    z0 = z_prior_mm if z_prior_mm is not None else (None if len(obs) == 1 else 10.0)
    if z0 is None:
        raise ValueError("single view needs z_prior_mm (top-surface height)")
    # initialise from the highest-resolution view with the prior plane
    cam0, xy0, _ = max(obs, key=lambda o: o[0].f / o[0].sigma_px)
    p0 = _init_from_view(cam0, xy0, z0)
    p0[4:6] = tilt_prior
    if len(obs) == 1:
        free, method = [0, 1, 3, 6], "single_view"
    else:
        free, method = ([0, 1, 2, 3, 6] + ([4, 5] if fit_tilt else [])), "two_view"
    zp = (z0, z_sigma_mm) if (z_sigma_mm and len(obs) > 1) else None
    p, cov, cost, _ = _solve(obs, p0, free, zprior=zp)
    if len(obs) > 1:  # a second pass from the joint solution (the plane-height prior can start far off)
        p, cov, cost, _ = _solve(obs, p, free, zprior=zp)
    return _make_model(p, cov, free, obs, names, method, border_mm, thickness_mm)


def resolve_corner_order(views, z_prior_mm=10.0):
    """Cameras may report the corner cycle starting at different corners (orientation is resolved per view
    upstream). Keeping view 0 as the reference, rotate the corner list of every other view by 0..3 and return
    (shifts, cost per shift list) minimising the joint reprojection cost. Ambiguity is flagged if the best two
    costs are within 2x of each other."""
    shifts, margins = [0], [None]
    for k in range(1, len(views)):
        costs = []
        for s in range(4):
            vs = [views[0], (views[k][0], np.roll(np.asarray(views[k][1], float), -s, axis=0))]
            try:
                m = fit_board(vs, z_prior_mm=z_prior_mm)
                c = sum(v ** 2 for v in m.reproj_rms_px.values())
            except Exception:
                c = np.inf
            costs.append(c)
        o = np.argsort(costs)
        shifts.append(int(o[0]))
        margins.append(float(costs[o[1]] / max(costs[o[0]], 1e-9)))
    return shifts, margins


def board_model_from_snapshot(cameras_and_corners, **kw):
    """Alias for fit_board; cameras_and_corners may contain None corners for a blocked view."""
    return fit_board([(c, uv) for c, uv in cameras_and_corners if uv is not None], **kw)


def main():
    import argparse
    ap = argparse.ArgumentParser(description="fit the board from one snapshot of each camera")
    ap.add_argument("--cams", required=True, help="json list of Camera dicts (name, K, dist, T_rc, sigma_px)")
    ap.add_argument("--corners", required=True, help='json {camera name: [[u,v] x4 in order a1,h1,h8,a8] or null}')
    ap.add_argument("--z", type=float, default=None, help="top-surface height mm (needed if only one view)")
    ap.add_argument("--border", type=float, default=None)
    ap.add_argument("--thickness", type=float, default=None)
    ap.add_argument("--out", default="board_model.json")
    a = ap.parse_args()
    cams = {c["name"]: Camera.from_dict(c) for c in json.load(open(a.cams))}
    cs = json.load(open(a.corners))
    m = fit_board([(cams[n], uv) for n, uv in cs.items() if uv is not None], z_prior_mm=a.z or a.thickness,
                  border_mm=a.border, thickness_mm=a.thickness)
    m.save(a.out)
    print(f"{m.method}: square {m.square_mm:.2f} +- {m.square_sigma_mm:.2f} mm, z {m.top_surface_z_mm:.1f}, yaw {m.yaw_deg:.2f} deg, rms {m.reproj_rms_px}")


if __name__ == "__main__":
    main()
