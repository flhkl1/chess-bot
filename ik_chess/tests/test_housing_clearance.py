"""The wrist camera housing is added with contype 0 (PR #177 4a1053be: it must not push pieces in the physics), so MuJoCo contacts and Clearance.min_dist never see it.
The harness therefore measures it with explicit mj_geomDistance (simtest.trace.housing_clearance). These tests would have caught the blind spot: a housing geom placed INSIDE a piece must
fail the invariant, and a clean start must pass. Needs #177 (Layout.wrist_geoms). One world, about 1 GB: run through dibs locally."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from simtest import Case  # noqa: E402
from simtest.invariants import INVARIANTS, Gates  # noqa: E402
from simtest.runner import Ctx, build  # noqa: E402
from simtest.trace import StreamTrace, housing_clearance, housing_geoms  # noqa: E402

pytest.importorskip("real.wrist_housing", reason="needs #177 (the measured wrist housing)")


@pytest.fixture(scope="module")
def stock():
    case = Case(seed=3, arm="stock", square=0.02725, border=0.015, piece_set="measured", offset_frac=0.0,
                extra=dict(near_gap=0.080, hinge_gap=0.0021, board_thick=0.01352, arm_raise=0.0431, two_robots=True, measured_housing=True))
    return build(case)


def test_the_stock_world_has_housing_geoms_with_no_contacts(stock):
    w, mo, pl, b = stock
    hs = housing_geoms(w.m, 0)
    assert hs, "no r0_wristmount_* geoms: the measured housing is missing"
    assert all(w.m.geom_contype[g] == 0 and w.m.geom_conaffinity[g] == 0 for g in hs), "the premise changed: the housing now takes part in contacts"


def test_clean_start_has_clearance(stock):
    w, mo, pl, b = stock
    d, _ = housing_clearance(w, mo, 0)
    assert d >= 0.0006, f"the housing is {1000 * d:.2f} mm from something at the parked start"


def test_a_housing_geom_inside_a_piece_fails_the_invariant(stock):
    w, mo, pl, b = stock
    import mujoco
    h = housing_geoms(w.m, 0)[0]
    mujoco.mj_kinematics(w.m, w.d)
    target = w.d.geom_xpos[h].copy()
    name = w.names[0]
    a = w.qadr[name]
    saved = w.d.qpos[a:a + 7].copy()
    try:
        w.d.qpos[a:a + 3] = target                                  # the piece's origin on the housing geom: the geoms overlap
        d, who = housing_clearance(w, mo, 0)
        assert d < 0.0, f"housing inside a piece reads {1000 * d:.2f} mm: explicit distance does not see contype-0 geoms"
        tr = StreamTrace()
        tr.hclear = [d]
        tr.clear_who[("housing", 0)] = who
        v = INVARIANTS["housing_clearance"](tr, Ctx(None, w, [mo], pl, None, Gates()))
        assert v and v[0].name == "housing_clearance"
    finally:
        w.d.qpos[a:a + 7] = saved
        mujoco.mj_kinematics(w.m, w.d)
