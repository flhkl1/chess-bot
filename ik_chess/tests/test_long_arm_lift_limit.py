"""Long arm: the powered shoulder_lift limit is -55 deg (PR #151: the steel spring-pin anchor stack touches the upper-arm plates at lift <= -60 deg with the elbow folded). Not for the stock arm."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ik_chess import arm as A
from ik_chess import scene as S



@pytest.fixture(autouse=True)
def _fixed_spring_mount(monkeypatch):
    monkeypatch.setenv("IK_SPRING", "post")          # these tests pin the -55 deg floor of the FIXED spring mount (the default is the current 70 mm spring, -7 deg: test_lift_floor_spring.py)

def test_long_arm_plans_never_go_below_minus_55_deg():
    lo0, hi0 = A.LO.copy(), A.HI.copy()
    try:
        S.apply_joint_limits("ext:140,150")
        assert abs(A.LO[1] - S.LIFT_PLAN_LIMIT_LONG) < 1e-9 and abs(np.degrees(A.LO[1]) + 55.0) < 0.01
        assert abs(A.HI[1] - S.LIFT_PLAN_UPPER_LONG) < 1e-9 and abs(np.degrees(A.HI[1]) - 75.0) < 0.01          # #300: the folded corner of the long arm
        assert S.JOINT_RANGE["shoulder_lift"][0] == S.LIFT_LIMIT_LONG          # the model range keeps the post: the rest poses exist
    finally:
        A.LO[:], A.HI[:] = lo0, hi0


def test_stock_arm_keeps_its_own_lift_range():
    lo0, hi0 = A.LO.copy(), A.HI.copy()
    try:
        S.apply_joint_limits("stock")
        assert A.LO[1] < np.radians(-90.0)
        assert A.HI[1] > np.radians(90.0)                    # the +75 deg soft limit is for the long follower only
    finally:
        A.LO[:], A.HI[:] = lo0, hi0


def _long_skills():
    from ik_chess.geometry import layout_for
    from ik_chess.motion import Skills
    from ik_chess.world import SimWorld
    L = layout_for(0.057, "long", two_robots=True, border=0.025)
    w = SimWorld(L, seed=3, arm="long")
    w.reset_arms()
    return w, Skills(w, 0, log=lambda *a: None)


def test_long_arm_ik_and_descents_stay_above_minus_55_deg_behaviourally():
    """Behavioural, not just the config constant: IK for targets close to the base (which would want a deeper lift) and the planner's descent paths for the back-rank pieces nearest the arm never go below -55 deg in the joint trace;
    a target that cannot be reached above it is refused (None / clipped), never planned below."""
    w, mo = _long_skills()
    lim = np.radians(-55.0) - 1e-6
    lo, hi = mo.srv._joint_limits()
    assert lo[1] < lim - 0.02, "the model range must keep the post so rest poses exist"
    q0 = mo.ready_pose()[:5]
    for xy in ((0.0, 0.06), (0.05, 0.08), (-0.05, 0.08), (0.0, 0.10)):          # close to the base
        for z in (0.0, 0.02, 0.05):
            q, *_ = mo.kin.solve(np.array([xy[0], xy[1], z]), 0.3, 0.0, q0)
            assert q[1] >= lim, f"IK for {xy} z={z} asks shoulder_lift {np.degrees(q[1]):.1f} deg"
    planned = 0
    traces = []
    for name in w.names:
        sq = w.where[name][1] if w.where.get(name, ("",))[0] == "sq" else None
        if sq is None or sq[1] not in "78":
            continue
        c = np.asarray(w.L.square_xy(sq), float)
        mo.at_home = False
        plan = mo.plan_descent(name, c, mo.ready_pose()[:5], mo.z_top)
        if plan is None or plan.get("blocked"):
            continue                                                    # refused: fine
        planned += 1
        qs = np.asarray(plan["qs"], float)
        traces.append(qs[:, 1].min())
        assert qs[:, 1].min() >= lim, f"{name} on {sq}: the descent goes to shoulder_lift {np.degrees(qs[:, 1].min()):.1f} deg"
    assert planned >= 4, f"only {planned} descents planned: the test would be vacuous"
