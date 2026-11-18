"""Numpy/cv2 Monte Carlo of board_geometry (fast, thousands of trials) + camera rig helpers.

Cameras: OpenCV convention (x right, y down, z forward). Overhead like Kripner's (eye (116,31,392), looks at
(116,220,-34), HFOV 74.9 deg, 1280x720, k1 = -0.44), diagonal ~45 deg elevation at a board corner."""
import numpy as np
from board_geometry import Camera, corners_from_params, fit_board, resolve_corner_order  # noqa: F401


def look_at(eye, target, up=(0, 0, 1)):
    eye, target = np.asarray(eye, float), np.asarray(target, float)
    z = target - eye
    z /= np.linalg.norm(z)
    x = np.cross(z, up)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    T = np.eye(4)
    T[:3, :3] = np.c_[x, y, z]
    T[:3, 3] = eye
    return T


def make_cam(name, eye, target, hfov_deg, size=(1280, 720), dist=(0, 0, 0, 0, 0), sigma_px=1.0):
    f = size[0] / 2 / np.tan(np.radians(hfov_deg) / 2)
    K = np.array([[f, 0, size[0] / 2], [0, f, size[1] / 2], [0, 0, 1]])
    return Camera(name, K, dist, look_at(eye, target), sigma_px)


def overhead_cam(**kw):
    return make_cam("overhead", (116, 31, 392), (116, 220, -34), 74.9, dist=(-0.44, 0.2, 0, 0, 0), **kw)


def diagonal_cam(board_xy=(116, 238), side=(1, -1), dist_mm=450, elev_deg=45, hfov=80, **kw):
    """Camera at a board corner direction `side` (unit-ish xy), `dist_mm` away horizontally."""
    d = np.array(side, float)
    d /= np.linalg.norm(d)
    eye = np.r_[np.array(board_xy) + d * dist_mm, dist_mm * np.tan(np.radians(elev_deg))]
    return make_cam("diagonal", eye, np.r_[board_xy, 0], hfov, dist=(-0.12, 0.03, 0, 0, 0), **kw)


def perturb_extrinsics(cam, rot_deg, trans_mm, rng, f_rel=0.0):
    """Return a copy with a random rotation error (deg, 1-sigma per axis) and translation error (mm, per axis)."""
    import cv2
    T = cam.T_rc.copy()
    dR = cv2.Rodrigues(np.radians(rng.normal(0, rot_deg, 3)))[0]
    T[:3, :3] = dR @ T[:3, :3]
    T[:3, 3] += rng.normal(0, trans_mm, 3)
    K = cam.K.copy()
    K[0, 0] *= 1 + rng.normal(0, f_rel)
    K[1, 1] = K[0, 0] if f_rel else K[1, 1]
    return Camera(cam.name, K, cam.dist, T, cam.sigma_px)


def common_perturb(cams, rot_deg, trans_mm, rng, about=(116, 238, 0)):
    """Same rigid error in the robot frame for all cameras (error of the touched board -> robot transform)."""
    import cv2
    R = cv2.Rodrigues(np.radians(rng.normal(0, rot_deg, 3)))[0]
    t = rng.normal(0, trans_mm, 3)
    a = np.array(about, float)
    out = []
    for c in cams:
        T = c.T_rc.copy()
        T[:3, :3] = R @ T[:3, :3]
        T[:3, 3] = R @ (T[:3, 3] - a) + a + t
        out.append(Camera(c.name, c.K, c.dist, T, c.sigma_px))
    return out


def random_board(rng, sq_mm, center=(116, 238), spread=(70, 50), yaw_spread=25, thick=15.0):
    c = np.array(center) + rng.uniform(-1, 1, 2) * spread
    yaw = np.radians(rng.uniform(-yaw_spread, yaw_spread))
    p = np.array([c[0], c[1], thick, yaw, 0, 0, 8 * sq_mm])
    return p


def evaluate(true_p, views_true, views_fit, rng, noise_px, z_prior=None, **kw):
    """views_true: cameras used to render pixels; views_fit: cameras (possibly perturbed) given to the fit."""
    X = corners_from_params(true_p)
    vs = []
    for ct, cf in zip(views_true, views_fit):
        uv = ct.project(X) + rng.normal(0, noise_px, (4, 2))
        vs.append((cf, uv))
    m = fit_board(vs, z_prior_mm=z_prior, **kw)
    Xe = np.array([m.corners_mm[c] for c in ("a1", "h1", "h8", "a8")])
    yaw_t = np.degrees(true_p[3])
    dyaw = (m.yaw_deg - yaw_t + 180) % 360 - 180
    return dict(corner_err=np.linalg.norm(Xe - X, axis=1), corner_xy=np.linalg.norm((Xe - X)[:, :2], axis=1),
                sq_err=m.square_mm - true_p[6] / 8, yaw_err=dyaw, z_err=m.top_surface_z_mm - true_p[2],
                model=m)
