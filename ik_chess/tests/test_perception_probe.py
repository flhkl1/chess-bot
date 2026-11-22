"""Planner-logic tests (geometry, gains, ordering, impossible boards). No recognition is evaluated here."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.perception import probe_planner as PP  # noqa: E402
from ik_chess.perception.rig import Rig  # noqa: E402
from ik_chess.perception.visibility import _blocked, expected_vis_from, view_stats  # noqa: E402


@pytest.fixture(scope="module")
def rig():
    return Rig.load()


def test_gain_zero_when_certain_and_nonneg():
    P = np.full((64, 13), 1e-6); P[:, 0] = 1 - 12e-6
    g = PP.expected_accuracy_after(P, np.full(64, 0.01), np.ones(64)) - P.max(1)
    assert np.all(g > -1e-9) and g.max() < 1e-4
    U = np.full((64, 13), 1 / 13)
    gu = PP.expected_accuracy_after(U, np.full(64, 0.01), np.ones(64), beta=1.0) - U.max(1)
    assert gu[0] == pytest.approx(0.99 - 1 / 13, abs=1e-9)          # one calibrated read from ignorance: accuracy = 1 - eta


def test_blind_view_has_no_gain():
    U = np.full((64, 13), 1 / 13)
    a = PP.expected_accuracy_after(U, np.full(64, 0.01), np.zeros(64))
    assert np.allclose(a, U.max(1))


def test_blocking_geometry():
    # a 40 mm cylinder at x=30 mm between a point at the origin (z=5) and a camera at x=90, z=20: the ray is below 40 mm there -> blocked; a camera at z=300 is not
    P = np.array([[0.0, 0.0, 5.0]])
    args = (np.array([[30.0, 0.0]]), np.array([11.0]), np.array([40.0]), np.zeros((1, 1), bool))
    assert _blocked(P, np.array([90.0, 0.0, 20.0]), *args)[0, 0]
    assert not _blocked(P, np.array([90.0, 0.0, 300.0]), *args)[0, 0]
    assert not _blocked(P, np.array([-60.0, 0.0, 20.0]), *args)[0, 0]     # camera on the other side of the point


def test_empty_board_sees_everything_in_frame(rig):
    c = rig.cams["overhead"].cam.center
    v, _ = expected_vis_from(rig, c, np.arange(64), np.full((1, 64), -1))
    assert np.all(v == 1.0)


def test_fixed_cameras_see_the_board(rig):
    for n in rig.cams:
        st = view_stats(rig, n)
        assert st["in_frame"].all() and st["px_sq"].min() > 15


def _toy_lib(rig, n=40, seed=0):
    rng = np.random.default_rng(seed)
    px = np.zeros((n, 64)); el = np.full((n, 64), 50.0)
    for j in range(n):
        px[j, rng.choice(64, 20, replace=False)] = 100.0
    q = rng.uniform(-1, 1, (n, 5))
    return PP.Library(q, np.tile(np.eye(4), (n, 1, 1)), px, el, np.full((n, 64), 150.0), (px > 0).astype(float))


def test_plan_from_ignorance_covers_every_square_and_reaches_target(rig):
    lib = _toy_lib(rig, 60)
    lib.px[:, :] = np.maximum(lib.px, 0)
    pl = PP.ProbePlanner(rig, lib, target=0.99)
    plan = pl.plan(np.full((64, 13), 1 / 13), np.zeros(5), max_views=40)
    seen = set(s for c in plan.covered for s in c)
    cover = set(np.flatnonzero((lib.px > 0).any(0)))
    assert seen == cover
    assert len(plan.views) == len(set(plan.views))
    assert plan.total_s == pytest.approx(sum(plan.times))


def test_tsp_order_is_optimal_for_small_sets(rig):
    lib = _toy_lib(rig, 8, 3)
    pl = PP.ProbePlanner(rig, lib)
    q0 = np.zeros(5)
    chosen = list(range(6))
    got = pl._order(chosen, q0)
    import itertools
    cost = lambda p: PP.joint_time(q0, lib.q[p[0]], pl.vmax) + sum(PP.joint_time(lib.q[p[i]], lib.q[p[i + 1]], pl.vmax) for i in range(len(p) - 1))  # noqa: E731
    assert cost(got) <= min(cost(p) for p in itertools.permutations(chosen)) + 1e-9


def test_impossible_boards_are_just_beliefs(rig):
    # no kings, nine white queens: nothing in the planner refers to legality; a confident impossible belief is left alone
    P = np.full((64, 13), 1e-4); P[:, 5] = 1 - 12e-4
    assert PP.board_conf(P) > 0.9
    pl = PP.ProbePlanner(rig, _toy_lib(rig), target=0.9)
    assert pl.plan(P, np.zeros(5)).views == []


def test_no_known_square_is_reprobed_when_target_met(rig):
    P = np.full((64, 13), 1e-5); P[:, 0] = 1 - 12e-5
    pl = PP.ProbePlanner(rig, _toy_lib(rig), target=0.99)
    assert pl.plan(P, np.zeros(5)).views == []


def test_certified_conf_is_capped_by_shared_error_floor():
    P = np.full((64, 13), 1e-9); P[:, 0] = 1 - 12e-9
    assert PP.certified_conf(P, 0.0) > 0.999
    assert PP.certified_conf(P, 1e-3) == pytest.approx((1 - 1e-3) ** 64)
    assert PP.certified_conf(P, 1e-3) < 0.99
