"""Solver test for scripts/long_arm/validate_fit.py + fit_kinematics.py with a KNOWN ground truth (not perception data).

The real sweep's joint poses are pushed through a perturbed model (joint offsets, camera-mount rotation, board yaw) to synthetic lattice corners with
0.3 px of noise; the fit must recover the well-pinned terms, predict held-out looks to sub-pixel error, and validate_fit's Jacobian must report the
terms the camera cannot see (the jaw-end offset) as unobservable and the mount-translation / board-offset terms as weakly pinned.
"""
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "scripts" / "long_arm"))
import fit_kinematics as FK  # noqa: E402
import validate_fit as VF  # noqa: E402

SWEEP = ROOT / "runs" / "20261203_231154"
NOISE_PX = 0.3
# p_true: joint offsets (rad), mount rotation (rad), mount translation (m), board offset (m), board yaw/tilt (rad), dtool
TRUE = {"dq_elbow": np.radians(2.0), "dq_wflex": np.radians(-1.5), "w_x": np.radians(1.0), "b_yaw": np.radians(0.5), "b_ty": np.radians(0.3)}


@pytest.fixture(scope="module")
def world():
    cfg, bm, wb, C = VF.setup(str(ROOT / "calib" / "ik_real_long.json"))
    wb.bm = bm
    real = FK.load_looks([str(SWEEP)])
    p = np.zeros(len(FK.NAMES))
    for k, v in TRUE.items():
        p[FK.NAMES.index(k)] = v
    rng = np.random.default_rng(0)
    looks = []
    for lk in real:
        dq = np.r_[0.0, p[0:4]]
        M = np.eye(4)
        M[:3, :3], M[:3, 3] = FK.rot(p[4:7]), p[7:10]
        T = wb.cam_pose(np.asarray(lk["q"], float) + dq) @ M
        Rb = FK.rot([p[14], p[15], p[13]])
        pts = np.array([FK.board_point(bm, f, r) for f, r, *_ in lk["corners"]])
        pts = C + (pts - C) @ Rb.T + p[10:13]
        uv, _ = FK.RF.project_points(T, wb.K, pts)
        uv = uv + rng.normal(0, NOISE_PX, uv.shape)
        looks.append(dict(lk, corners=[[f, r, float(u), float(v)] for (f, r, *_), (u, v) in zip(lk["corners"], uv)]))
    return cfg, bm, wb, C, looks, p


def rms(x):
    return float(np.sqrt(np.mean(np.asarray(x) ** 2)))


def test_fit_recovers_pinned_terms_and_predicts_held_out(world):
    cfg, bm, wb, C, looks, p = world
    allk = set(range(len(looks)))
    f = VF.fit(looks, allk, wb, bm, C)
    assert rms(VF.data_resid(f.x, looks, wb, bm, C, allk)) < 1.0                 # 0.3 px noise: the model class contains the truth
    for name in ("dq_elbow", "dq_wflex", "w_x", "b_yaw"):                        # the terms the Jacobian says are pinned
        i = FK.NAMES.index(name)
        assert abs(f.x[i] - p[i]) < np.radians(0.5), (name, np.degrees(f.x[i]), np.degrees(p[i]))
    heights = sorted({round(lk["height_m"], 3) for lk in looks})
    held = {k for k, lk in enumerate(looks) if round(lk["height_m"], 3) == heights[-1]}
    g = VF.fit(looks, allk - held, wb, bm, C)
    assert rms(VF.data_resid(g.x, looks, wb, bm, C, held)) < 1.5                  # leave-one-height-out, in px


def test_jacobian_flags_unobservable_and_weak_terms(world):
    cfg, bm, wb, C, looks, p = world
    allk = set(range(len(looks)))
    J = VF.jac(p, looks, wb, bm, C, allk)
    assert np.abs(J[:, FK.NAMES.index("dtool")]).max() < 1e-9                    # camera-only data cannot see the jaw-end offset
    H = J.T @ J / 2.0 ** 2
    post = np.sqrt(np.diag(np.linalg.inv(H + np.diag(1 / FK.SIG ** 2))))
    pinned = {n: 1 - post[i] / FK.SIG[i] for i, n in enumerate(FK.NAMES)}
    assert pinned["dq_elbow"] > 0.8 and pinned["b_yaw"] > 0.8                    # seen well
    assert max(pinned[n] for n in ("t_x", "t_y", "t_z", "b_dx", "b_dy", "b_dz")) < 0.5   # mount translation vs board offset: weak
