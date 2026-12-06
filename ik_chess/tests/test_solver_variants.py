"""#367: the analytic-Jacobian solver variant (ik_chess/solver_variants.py), measurement only. Its Jacobian must equal the forward-difference one and mj_jacSite's, and its solutions must satisfy the planner's acceptance.
Run from ik_chess/ through dibs (one world, ~1 GB): MUJOCO_GL=osmesa python -m pytest tests/test_solver_variants.py -q"""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import sys
from pathlib import Path

import chess
import mujoco
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "ik_chess"), str(ROOT / "ik_chess" / "scripts")]


@pytest.fixture(scope="module")
def kin():
    import matrix_check as MC
    import scorecard as SC
    from ik_chess.world import SimWorld
    L = SC.make_layout("long", "b57", MC.resolve_set("measured"), SC.NEAR_GAP[("long", "b57")], SC.RISER_MM[("long", "b57")] * 1e-3, "team")
    w = SimWorld(L, seed=1, arm=MC.ARMS["long"], offset_frac=0.0, knight_tidy=True)
    w.setup(chess.Board())
    w.reset_arms()
    return w.kins[0], w


def test_analytic_jacobian_matches_finite_differences_and_mj_jacSite(kin):
    from ik_chess import solver_variants as SV
    k, w = kin
    rng = np.random.default_rng(3)
    for _ in range(25):
        q = SV.LO + (SV.HI - SV.LO) * rng.uniform(0.15, 0.85, 5)
        p, _R = k.fk(q + rng.normal(0, 0.1, 5).clip(-0.2, 0.2))          # a reachable-ish target near the arm
        rad = p[:2] - k.pan_xy
        rad = rad / np.linalg.norm(rad)
        yaw, tilt = rng.uniform(-3, 3), np.deg2rad(rng.uniform(-30, 30))
        r0, J, *_ = SV.jacobian_analytic(k, q, p, rad, yaw, tilt)
        mujoco.mj_comPos(k.m, k.d)
        jp, jr = np.zeros((3, k.m.nv)), np.zeros((3, k.m.nv))
        mujoco.mj_jacSite(k.m, k.d, jp, jr, k.site)
        dofs = [int(k.m.jnt_dofadr[j]) for j in SV._joint_ids(k)]
        assert np.allclose(J[:3], jp[:, dofs] * 1000.0, atol=1e-6)
        Jfd = np.empty((5, 5))
        for i in range(5):
            d = q.copy()
            d[i] += 1e-6
            Jfd[:, i] = (SV.jacobian_analytic(k, d, p, rad, yaw, tilt)[0] - r0) / 1e-6
        assert np.allclose(J, Jfd, rtol=1e-3, atol=1e-2), np.abs(J - Jfd).max()


def test_analytic_solver_reaches_what_the_numeric_one_reaches(kin):
    from ik_chess import solver_variants as SV
    k, w = kin
    rng = np.random.default_rng(5)
    a_ok = f_ok = both = 0
    for _ in range(20):
        q = SV.LO + (SV.HI - SV.LO) * rng.uniform(0.25, 0.75, 5)
        p, R = k.fk(q)
        tilt, yaw = k.tilt_yaw_deg(q)
        seed = q + rng.normal(0, 0.15, 5)
        a = SV.solve_analytic(k, p, yaw, tilt, seed, iters=60)
        f = SV.VARIANTS["fd"](k, p, yaw, tilt, seed, iters=60)
        ao, fo = a[1] < 6e-4 and a[2] < 2.0 and abs(a[3]) < 0.07, f[1] < 6e-4 and f[2] < 2.0 and abs(f[3]) < 0.07
        a_ok, f_ok, both = a_ok + ao, f_ok + fo, both + (ao and fo)
        if ao:
            assert np.linalg.norm(k.fk(a[0])[0] - p) < 6e-4
    assert a_ok >= f_ok - 1 and a_ok >= 14, (a_ok, f_ok, both)


def test_closed_form_seeding_is_off_by_default_and_solves_what_a_far_seed_does_not(kin):
    from ik_chess import arm as A, solver_variants as SV
    k, w = kin
    assert A.Kin.solve is SV.VARIANTS["fd"]                       # importing the variants installs nothing
    rng = np.random.default_rng(7)
    fd_ok = cf_ok = 0
    for _ in range(30):
        q = SV.LO + (SV.HI - SV.LO) * rng.uniform(0.15, 0.85, 5)
        p, _R = k.fk(q)
        tilt, yaw = k.tilt_yaw_deg(q)
        far = SV.LO + (SV.HI - SV.LO) * rng.uniform(0.0, 1.0, 5)          # a seed on another branch
        a = SV.VARIANTS["fd"](k, p, yaw, tilt, far, iters=60)
        b = SV.solve_cf_seed(k, p, yaw, tilt, far, iters=60)
        fd_ok += bool(a[1] < 6e-4 and a[2] < 2.0 and abs(a[3]) < 0.07)
        cf_ok += bool(b[1] < 6e-4 and b[2] < 2.0 and abs(b[3]) < 0.07)
    # measured 2026-11-30: fd 21 of 30, closed-form seeding 29 of 30 (the closed form is not complete: it misses poses at a joint limit, see docs/MOTION_CACHE.md 7d)
    assert cf_ok > fd_ok and cf_ok >= 27, (fd_ok, cf_ok)
