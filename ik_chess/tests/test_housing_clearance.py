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


def _live_snapshot(w):
    return (w.d.geom_xpos.copy(), w.d.site_xpos.copy(), int(w.d.ncon))


def _perturbed(w):
    """Move one joint without refreshing the derived arrays, as after a mj_step (xpos lags qpos by one step)."""
    a = int(w.m.jnt_qposadr[0])
    saved = w.d.qpos[a]
    w.d.qpos[a] = saved + 0.05
    return a, saved


def test_the_trace_measurements_do_not_touch_the_live_data(stock):
    """#261: housing_clearance / housing_held_clearance / piece_margins_contact called mj_kinematics and mj_collision on the LIVE MjData, which refreshes xpos, site_xpos and the contact list that
    the planner's and the servo's hooks read between two ticks. Tracing a move then changed its outcome (stock team27-measured e2e4: without the trace the pawn held, with it the pawn pivoted out of
    the jaws on the lift). The measurements run on a private copy now."""
    from simtest.trace import housing_held_clearance, piece_margins_contact
    w, mo, pl, b = stock
    a, saved = _perturbed(w)
    try:
        before = _live_snapshot(w)
        housing_clearance(w, mo, 0)
        housing_held_clearance(w, mo, 0, w.names[0])
        piece_margins_contact(w)
        after = _live_snapshot(w)
        assert np.array_equal(before[0], after[0]) and np.array_equal(before[1], after[1]), "a trace measurement refreshed xpos / site_xpos on the live data"
        assert before[2] == after[2], "a trace measurement recomputed the live contact list"
    finally:
        w.d.qpos[a] = saved
        import mujoco
        mujoco.mj_kinematics(w.m, w.d)


def test_the_read_only_check_can_fail(stock, monkeypatch):
    """The test above must be able to fail: measuring on the live data (the old behaviour) changes xpos."""
    from simtest import trace as tr_mod
    w, mo, pl, b = stock
    monkeypatch.setattr(tr_mod, "_scratch", lambda world: world.d)
    a, saved = _perturbed(w)
    try:
        before = _live_snapshot(w)
        tr_mod.housing_clearance(w, mo, 0)
        after = _live_snapshot(w)
        assert not np.array_equal(before[0], after[0]), "the perturbation did not show: the read-only test would pass vacuously"
    finally:
        w.d.qpos[a] = saved
        import mujoco
        mujoco.mj_kinematics(w.m, w.d)
