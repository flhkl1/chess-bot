"""Accuracy of estimating a BoardSurface from wrist-camera views of the 9x9 lattice corners, in simulation (no MuJoCo).

Bundle adjustment: unknowns = surface coefficients (incl. the plane terms, weak prior from the touch-calibrated plane) + one 6-DoF correction per view
(prior = the believed FK/hand-eye error). Truth poses are perturbed by (a) iid per-view error, (b) a correlated reach-dependent droop + a constant hand-eye offset
(the case that mimics a warp). Reports, per square centre: SHAPE error (difference to the truth after removing the best plane: what the wrist views can see) and ABSOLUTE
height error (what a grasp z needs), against the flat assumption's own error. Occlusion: 'empty' sees every corner, 'start' hides the corners of ranks 1-2 and 7-8.
Run: python scripts/surface_ba_sim.py [--trials N]"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.surface import BoardSurface, basis_terms, eval_basis, ridge_surface, rollup_surface  # noqa: E402

K_INT = np.array([[493.0, 0, 640.0], [0, 493.0, 360.0], [0, 0, 1]])
IMG = (1280, 720)


def look_at(pos, tgt, roll=0.0):
    z = tgt - pos
    z /= np.linalg.norm(z)
    x = np.cross(z, [0, 0, 1.0]) if abs(z[2]) < 0.99 else np.array([1.0, 0, 0])
    x = x / np.linalg.norm(x)
    y = np.cross(z, x)                                     # camera y points down in the image
    R = np.c_[x, y, z]
    return R @ Rot.from_rotvec([0, 0, roll]).as_matrix(), pos


def project(Rcw, tcw, P):
    """camera <- world: pc = R^T (P - t); pixels."""
    pc = (P - tcw) @ Rcw
    uv = pc[:, :2] / pc[:, 2:3] * 493.0 + [640.0, 360.0]
    return uv, pc[:, 2]


def lattice(L):
    s = L.square
    g = (np.arange(9) - 4) * s
    U, V = np.meshgrid(g, g)
    uv = np.c_[U.ravel(), V.ravel()]
    ri = np.repeat(np.arange(9), 9)                        # row index (v direction) of each lattice point
    xy = np.asarray(L.center) + uv @ np.array([[np.cos(np.deg2rad(L.yaw_deg)), np.sin(np.deg2rad(L.yaw_deg))], [-np.sin(np.deg2rad(L.yaw_deg)), np.cos(np.deg2rad(L.yaw_deg))]])
    return xy, ri


def make_views(L, rng, nviews, base_xy=(0.0, 0.0)):
    c = np.array([L.center[0], L.center[1], L.board_top])
    out = []
    for _ in range(nviews):
        ang = rng.uniform(-0.9, 0.9)
        r = rng.uniform(0.10, 0.17)                         # horizontal stand-off from the board point looked at, toward the robot (near side)
        look = c + [rng.uniform(-0.05, 0.05), rng.uniform(-0.06, 0.06), 0]
        pos = look + [-r * np.sin(ang) * 0.7, -r * np.cos(ang) - 0.0, rng.uniform(0.11, 0.19)]
        out.append(look_at(pos, look, rng.normal(0, 0.1)))
    return out


def pose_error(Rt, tt, rng, mode, base_xy=(0.0, 0.0), hand_eye=None):
    """FK pose = truth composed with the error. iid: per-view 6-DoF; corr: reach-dependent droop (down + short, 13 mm at r=0.30 m, quadratic) + constant hand-eye offset."""
    dt = np.zeros(3)
    dR = np.eye(3)
    if mode in ("iid", "both"):
        dt = dt + rng.normal(0, 1.6e-3, 3)
        dR = Rot.from_rotvec(rng.normal(0, np.deg2rad(0.25), 3)).as_matrix() @ dR
    if mode in ("corr", "both"):
        d = tt[:2] - np.asarray(base_xy)
        r = np.linalg.norm(d)
        droop = 13e-3 * (r / 0.30) ** 2
        dt = dt + np.array([-0.5 * droop * d[0] / r, -0.5 * droop * d[1] / r, -droop])
        dR = Rot.from_rotvec([np.deg2rad(0.6) * (r / 0.30) ** 2, 0, 0]).as_matrix() @ dR      # the pitch droop
        he = hand_eye if hand_eye is not None else (np.array([1.2e-3, -1.0e-3, 0.9e-3]), np.array([0.2, -0.15, 0.1]))
        dt = dt + Rt @ he[0]
        dR = dR @ Rot.from_rotvec(np.deg2rad(he[1])).as_matrix()
    return Rt @ dR, tt + dt


def run_trial(L, S_true, rng, mode, occl, nviews=14, px_sigma=0.4, order=3, prior_t=3e-3, prior_r=0.4, plane_prior_mm=1.5):
    xy, ri = lattice(L)
    z_true = S_true.height(xy)
    P = np.c_[xy, z_true]
    keep_row = np.ones(81, bool)
    if occl == "start":
        keep_row = (ri >= 2) & (ri <= 6)                     # lattice lines 2..6: the ranks-1-2 and 7-8 lines are hidden by pieces
    views = make_views(L, rng, nviews)
    obs = []
    for Rt, tt in views:
        uv, depth = project(Rt, tt, P)
        vis = (depth > 0.03) & (uv[:, 0] > 20) & (uv[:, 0] < IMG[0] - 20) & (uv[:, 1] > 20) & (uv[:, 1] < IMG[1] - 20) & keep_row
        Rf, tf = pose_error(Rt, tt, rng, mode)
        obs.append((Rf, tf, np.where(vis)[0], uv[vis] + rng.normal(0, px_sigma, (vis.sum(), 2))))
    if sum(len(o[2]) for o in obs) < 30:
        return None
    Bl = BoardSurface.from_layout(L, order=order)
    K = Bl.nterms
    B = eval_basis(order, Bl._uvn(xy))                       # (81, K)
    # the touch-calibrated plane is itself imperfect: the prior is centred on the TRUE plane terms + a random plane error (offset 1.5 mm, tilt 0.3 deg), never on the truth
    T = basis_terms(order)
    ct = np.asarray(S_true.coef) if S_true.coef else np.zeros(len(T))
    sg = np.zeros(len(T)); pc = np.zeros(len(T))
    for k, (kind, i, j) in enumerate(T):
        if kind == "leg" and i + j <= 1:
            sg[k] = plane_prior_mm * 1e-3 if (i, j) == (0, 0) else np.tan(np.deg2rad(0.3)) * Bl.half
            pc[k] = ct[k] + rng.normal(0, sg[k])

    def unpack(x):
        return x[:K], x[K:].reshape(len(obs), 6)

    def resid(x):
        c, d = unpack(x)
        z = L.board_top + B @ c
        Pw = np.c_[xy, z]
        out = []
        for (Rf, tf, idx, uv), di in zip(obs, d):
            Rc = Rf @ Rot.from_rotvec(di[3:]).as_matrix()
            tc = tf + di[:3]
            pu, _ = project(Rc, tc, Pw[idx])
            out.append(((pu - uv) / px_sigma).ravel())
        pri = [d[:, :3].ravel() / prior_t, d[:, 3:].ravel() / np.deg2rad(prior_r)]
        # plane terms (Legendre (0,0), (1,0), (0,1)) are gauge-coupled to the pose corrections: weak prior from the touch-calibrated plane
        pl = [(c[k] - pc[k]) / sg[k] for k, (kind, i, j) in enumerate(basis_terms(order)) if kind == "leg" and i + j <= 1]
        return np.concatenate(out + pri + [np.array(pl)])

    x0 = np.zeros(K + 6 * len(obs))
    sol = least_squares(resid, x0, method="trf", x_scale=np.r_[np.full(K, 1e-3), np.tile([2e-3] * 3 + [5e-3] * 3, len(obs))], max_nfev=60)
    c, _ = unpack(sol.x)
    # covariance of c from the Jacobian
    J = sol.jac
    cov = np.linalg.pinv(J.T @ J)[:K, :K]
    S_est = Bl.with_coef(c, cov=cov, method="ba")
    return S_true, S_est


def metrics(L, S_true, S_est):
    sq = [f + r for f in "abcdefgh" for r in "12345678"]
    xy = np.array([L.square_xy(s) for s in sq])
    e = S_est.height(xy) - S_true.height(xy)                       # per-square height error
    A = np.c_[np.ones(len(xy)), xy - xy.mean(0)]
    ep = e - A @ np.linalg.lstsq(A, e, rcond=None)[0]              # shape error: plane removed
    rows = np.array([int(s[1]) for s in sq])
    under = (rows <= 2) | (rows >= 7)
    flat = S_true.height(xy) - L.board_top                         # the flat assumption's own error
    return dict(abs_rms=float(np.sqrt(np.mean(e ** 2))), abs_max=float(np.abs(e).max()), shape_rms=float(np.sqrt(np.mean(ep ** 2))),
                shape_max=float(np.abs(ep).max()), abs_rms_pieces_ranks=float(np.sqrt(np.mean(e[under] ** 2))),
                shape_rms_pieces_ranks=float(np.sqrt(np.mean(ep[under] ** 2))), flat_rms=float(np.sqrt(np.mean(flat ** 2))), flat_max=float(np.abs(flat).max()),
                sigma_med=float(np.median(S_est.sigma_z(xy))))


def zdata(L, S_true, S_est):
    """Per square: realised error e, the fit-only sigma, and the distance from the board centre (for the plane-calibration term)."""
    sq = [f + r for f in "abcdefgh" for r in "12345678"]
    xy = np.array([L.square_xy(s) for s in sq])
    e = S_est.height(xy) - S_true.height(xy)
    return e, S_est.sigma_z(xy), np.linalg.norm(S_est.local(xy), axis=1)


def sig_total(sf, r, off_m, tilt_deg):
    return np.sqrt(sf ** 2 + off_m ** 2 + (np.tan(np.deg2rad(tilt_deg)) * r) ** 2)


def coverage(cases, off_m, tilt_deg):
    """{case: (std of z, cov1, cov2)} with z = realised error / sigma_z, pooled over trials and squares."""
    out = {}
    for k, trials in cases.items():
        z = np.concatenate([e / sig_total(sf, r, off_m, tilt_deg) for e, sf, r in trials])
        out[k] = (float(z.std()), float(np.mean(np.abs(z) < 1)), float(np.mean(np.abs(z) < 2)))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--trials", type=int, default=12)
    ap.add_argument("--views", type=int, default=14)
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    L = layout_for(0.0309, "short")
    boards = {"ridge2deg": ridge_surface(L, kink_deg=2.0), "rollup_mild": rollup_surface(L, bow_mm=2.0, twist_mm=1.0, edge_curl_mm=1.0),
              "rollup_bad": rollup_surface(L, bow_mm=4.0, twist_mm=3.0, edge_curl_mm=3.0), "flat": BoardSurface.from_layout(L).with_coef(np.zeros(12))}
    res = {}
    cases = {}
    print(f"{'board':12s} {'pose err':5s} {'occl':6s} | abs rms  abs max | shape rms shape max | under-pieces abs / shape | flat rms/max | pred sigma  (mm, median over trials)")
    for bn, St in boards.items():
        for mode in ("none", "iid", "corr", "both"):
            for occl in ("empty", "start"):
                rng = np.random.default_rng(7)
                ms = []
                for _ in range(a.trials):
                    r = run_trial(L, St, rng, mode, occl, nviews=a.views)
                    if r:
                        ms.append(metrics(L, *r))
                        cases.setdefault(f"{bn}|{mode}|{occl}", []).append(zdata(L, *r))
                if not ms:
                    continue
                m = {k: float(np.median([x[k] for x in ms]) * 1e3) for k in ms[0]}
                res[f"{bn}|{mode}|{occl}"] = m
                print(f"{bn:12s} {mode:5s} {occl:6s} | {m['abs_rms']:6.2f} {m['abs_max']:6.2f} | {m['shape_rms']:6.2f} {m['shape_max']:6.2f} | {m['abs_rms_pieces_ranks']:6.2f} / {m['shape_rms_pieces_ranks']:6.2f} | {m['flat_rms']:5.2f}/{m['flat_max']:5.2f} | {m['sigma_med']:5.2f}", flush=True)
    # ---- calibration of sigma_z: realised error / sigma_z should be ~N(0, 1) per square
    print("\nsigma_z calibration: pooled z = error / sigma_z; N(0,1) has std 1, cov1 0.683, cov2 0.954")
    real = {k: v for k, v in cases.items() if k.split("|")[1] != "none"}          # 'none' = no pose error at all (not a realistic case)
    # The realistic regime is correlated pose error (hand-eye 2.8 mm, servo droop): there the error is a near-common offset of the whole board per trial, so the
    # per-trial coverage is all-or-nothing. Pick the plane term whose POOLED coverage over the corr/both cases is closest to N(0,1) (0.683 / 0.954), and report every case.
    corr = {k: v for k, v in cases.items() if k.split("|")[1] in ("corr", "both")}
    best = None
    print("  scan over the corr/both cases (pooled): plane sigma mm, tilt deg -> std, cov1, cov2, worst-case cov2")
    for off in (0.0, 0.5e-3, 1.0e-3, 1.25e-3, 1.5e-3, 1.75e-3, 2.0e-3, 2.5e-3):
        for tl in (0.0, 0.2, 0.3, 0.5):
            cv = coverage(corr, off, tl)
            sd = float(np.mean([v[0] for v in cv.values()])); c1 = float(np.mean([v[1] for v in cv.values()])); c2 = float(np.mean([v[2] for v in cv.values()]))
            worst = min(v[2] for v in cv.values())
            err = abs(c1 - 0.683) + abs(c2 - 0.954)
            print(f"  {off*1e3:.2f} mm, {tl:.1f} deg -> std {sd:.2f} cov1 {c1:.3f} cov2 {c2:.3f} worst cov2 {worst:.3f}")
            if best is None or err < best[0]:
                best = (err, off, tl)
    _, off, tl = best
    print(f"\nCHOSEN (pooled corr/both coverage closest to N(0,1)): plane sigma {off*1e3:.2f} mm, tilt {tl:.1f} deg")
    cv = coverage(cases, off, tl)
    for k, (sd, c1, c2) in cv.items():
        print(f"  {k:28s} z std {sd:.2f}  cov1 {c1:.3f}  cov2 {c2:.3f}")
    res["chosen"] = dict(plane_sigma_m=off, tilt_sigma_deg=tl, coverage={k: list(v) for k, v in cv.items()})
    if a.out:
        Path(a.out).write_text(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
