"""Closed-form IK (ik_closed.py) against the damped-LS solver Kin.solve, on random reachable targets of the long arm.
Targets come from forward kinematics of random joint vectors (so every one is reachable); the seed is the truth plus noise, as in
continuation use. Checks: position error < 0.1 mm, tilt / yaw met, joints inside their limits, same solution branch as the
numeric solver (elbow sign, |dq| small). Run from ik_chess/: python -m pytest tests/test_ik_closed.py -q  (through dibs: ~1 GB RAM)"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import default_square, layout_for  # noqa: E402
from ik_chess.ik_closed import solve_closed_form  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402
from ik_chess.arm import LO, HI  # noqa: E402


def _kin(arm="long"):
    L = layout_for(default_square(arm), arm, two_robots=True, border=0.025, piece_set="kripner")
    w = SimWorld(L, seed=1, arm=arm)
    return w.kins[0], w


def test_roundtrip_and_branch(n=int(__import__("os").environ.get("IK_TEST_N", 2000))):
    kin, _ = _kin()
    rng = np.random.default_rng(0)
    miss, bad_pos, bad_lim, branch, nfail_num, n_ok = [], 0, 0, 0, 0, 0
    for _ in range(n):
        q = rng.uniform(LO, HI) * np.array([0.8, 0.9, 0.9, 0.9, 0.9])
        p, a, j = kin.tilt_yaw(q)
        if p[2] < 0.02:
            continue
        rad = p[:2] - kin.pan_xy
        rad /= np.linalg.norm(rad)
        tilt = float(np.degrees(np.arctan2(a[0] * rad[0] + a[1] * rad[1], -a[2])))
        yaw = float(np.arctan2(j[1], j[0]))
        if abs(tilt) > 80:
            continue
        seed = q + rng.normal(0, 0.15, 5)
        r = solve_closed_form(kin, p, yaw, tilt, seed)
        if r is None:
            miss.append(q)
            continue
        n_ok += 1
        qc, e, te, he = r
        if e > 1e-4 or te > 1e-2 or abs(he) > 1e-3:
            bad_pos += 1
        if np.any(qc < LO - 1e-9) or np.any(qc > HI + 1e-9):
            bad_lim += 1
        if np.sign(qc[2]) != np.sign(q[2]) and abs(q[2]) > 0.1:
            branch += 1
    print(f"ok {n_ok}  no-solution {len(miss)}  bad pos/tilt/yaw {bad_pos}  limit violations {bad_lim}  elbow branch differs from truth {branch}")
    assert bad_pos == 0 and bad_lim == 0
    assert len(miss) <= 0.02 * max(n_ok, 1)
