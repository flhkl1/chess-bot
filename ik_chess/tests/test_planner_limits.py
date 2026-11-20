"""Every planner output lies inside the joint limits the executor guard enforces (the arm's own range: the long arm's shoulder_lift is clipped at the spring post, -0.995 rad).
The via-poses of the arcs (`Skills._mids`, used by travel/leave_home/go_home) had hard-coded lifts of -1.0 and -1.3 rad: 0.3 rad outside the long arm's range, so the executor refused the path
(g016 Nd7 4 mm offset: "waypoint 30 of 67 is 0.31 rad outside on joint 1"). Run for the stock (extended) and the long arm.
Run from ik_chess/: python -m pytest tests/test_planner_limits.py -q"""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402

TOL = 1e-6


def _skills(arm):
    sq = 0.057 if arm == "long" else 0.040
    L = layout_for(sq, arm, two_robots=True, border=0.025)
    w = SimWorld(L, seed=3, arm=arm)
    w.reset_arms()
    return w, Skills(w, 0, log=lambda *a: None)


@pytest.mark.parametrize("arm", ["extended", "long"])
def test_via_poses_inside_the_executor_limits(arm):
    w, mo = _skills(arm)
    lo, hi = mo.srv._joint_limits()
    rng = np.random.default_rng(0)
    for _ in range(20):
        a = np.concatenate([rng.uniform(lo, hi), [0.3]])
        b = np.concatenate([rng.uniform(lo, hi), [0.3]])
        for mids in mo._mids(a, b):
            for q in mids:
                assert (q[:5] >= lo - TOL).all() and (q[:5] <= hi + TOL).all(), f"{arm}: via-pose {np.round(q[:5], 3)} outside {np.round(lo, 3)}..{np.round(hi, 3)}"


@pytest.mark.parametrize("arm", ["extended", "long"])
def test_ik_solutions_and_paths_inside_the_executor_limits(arm):
    w, mo = _skills(arm)
    lo, hi = mo.srv._joint_limits()
    q0 = mo.ready_pose()[:5]
    n = 0
    for xy in ((0.10, 0.15), (0.0, 0.2), (-0.1, 0.18), (0.12, 0.25)):
        for z in (0.03, 0.09, 0.16):
            q, pe, te, he = mo.kin.solve(np.array([xy[0], xy[1], z]), 0.3, 0.0, q0)
            assert (q >= lo - TOL).all() and (q <= hi + TOL).all(), f"{arm}: IK solution {np.round(q, 3)} outside the range"
            n += 1
    path = mo._joint_path(np.append(q0, 0.3), np.append(np.clip(q0 + 0.4, lo, hi), 0.3))
    P = np.array(path)
    assert (P[:, :5] >= lo - TOL).all() and (P[:, :5] <= hi + TOL).all()
    assert n == 12
