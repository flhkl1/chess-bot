"""Scoped rest-pose clearance gate (issue #113). The parked pose needs 30 mm against pieces, board, clock, trays and the other robot, except that the pan-invariant housings (base,
shoulder) are gated against the board slab at the motion gate: at pan 0 the shoulder is 29.44 mm from the slab at the recommended gap, the same clearance every normal move has in play.
These tests keep the exemption from growing: (1) the exempted geoms belong ONLY to the base and shoulder bodies, (2) those bodies do not move with lift/elbow/wrist/gripper,
(3) a link that moves with lift/elbow/wrist is still held to 30 mm against the board, (4) the housing exemption is real (housing-board is the only pair taken out of the 30 mm number).
Run from ik_chess/ (needs ~3 GB: python -m pytest tests/test_rest_gate.py -q, through dibs)."""
import sys
from pathlib import Path

import mujoco
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import restpose as R  # noqa: E402


@pytest.fixture(scope="module")
def rig():
    w = R.make_world("long", 0.057, 0.025)
    return w, R.Geo(w)


def _pose(w, q4):
    q = np.array([q4[0], q4[1], q4[2], q4[3], 0.0, 0.3])
    R.set_poses(w, [q, q])


def test_exempt_geoms_are_only_base_and_shoulder(rig):
    w, geo = rig
    for k in (0, 1):
        rb = geo.rb[k]
        gs = R.housing_geoms(w, geo, k)
        assert gs, "the housings have collidable geoms"
        assert {int(w.m.geom_bodyid[g]) for g in gs} <= {rb["base"], rb["shoulder"]}


def test_housing_pose_is_independent_of_lift_elbow_wrist(rig):
    w, geo = rig
    pan = 0.4
    ref = None
    for q4 in [(pan, 0.0, 0.0, 0.0), (pan, -0.9, 1.5, 1.2), (pan, 1.0, -1.2, -1.5)]:
        _pose(w, q4)
        cur = [np.r_[w.d.geom_xpos[g], w.d.geom_xmat[g]] for k in (0, 1) for g in R.housing_geoms(w, geo, k)]
        if ref is None:
            ref = cur
        else:
            assert np.allclose(ref, cur, atol=1e-9)


def test_housing_pose_depends_on_pan(rig):
    """(the exemption is a function of pan and the layout only: it is not constant in pan, so a pan-0 pose cannot hide behind it at other pans)"""
    w, geo = rig
    _pose(w, (0.0, 0.0, 0.0, 0.0))
    a = [w.d.geom_xmat[g].copy() for g in R.housing_geoms(w, geo, 0)]
    _pose(w, (1.0, 0.0, 0.0, 0.0))
    b = [w.d.geom_xmat[g].copy() for g in R.housing_geoms(w, geo, 0)]
    assert any(not np.allclose(x, y) for x, y in zip(a, b))


def test_moving_links_keep_the_30mm_margin_against_the_board(rig):
    w, geo = rig
    _pose(w, (0.0, 0.9, 0.9, 1.4))                 # the forearm / wrist reach down toward the board
    c, cls, hb = R.clearance_scoped(w, 0, geo)
    assert c < R.CLEAR_MIN, (c, cls)


def test_scoped_number_equals_full_number_when_the_housing_is_not_the_nearest(rig):
    w, geo = rig
    _pose(w, (0.0, 0.9, 0.9, 1.4))
    full, _ = R.clearance(w, 0, geo)
    c, cls, hb = R.clearance_scoped(w, 0, geo)
    assert abs(min(full, 0.08) - min(c, hb, 0.08)) < 1e-9 and c >= full - 1e-9
