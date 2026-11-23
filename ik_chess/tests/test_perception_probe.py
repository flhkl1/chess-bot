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


# ---- runner API: the shared-error floor is required --------------------------------------------------------------
class _StubReader:
    def read_views(self, views):
        return np.full((64, 13), 1 / 13)


def test_api_refuses_without_a_floor(rig):
    from ik_chess.perception.api import ProbeSession
    lib = _toy_lib(rig)
    with pytest.raises(TypeError):
        ProbeSession(rig, lib, _StubReader())                                   # no floor at all
    for bad in (0, 0.0, None, 1.0, -1e-3, "0.01"):
        with pytest.raises(ValueError):
            ProbeSession(rig, lib, _StubReader(), shared_error_floor=bad)


def test_cannot_certify_lists_unresolved_by_risk(rig):
    from ik_chess.perception.api import ProbeSession
    s = ProbeSession(rig, _toy_lib(rig), _StubReader(), shared_error_floor=1e-2, prune=None)
    P = np.full((64, 13), 1e-9); P[:, 0] = 1 - 12e-9
    P[10] = 1 / 13
    s.P = P
    c = s.certify()
    assert not c["certified"] and "cannot certify" in c["reason"] and c["attainable"] < 0.99
    assert c["unresolved"][0][0] == "c2" and c["unresolved"][0][1] > c["unresolved"][1][1]       # square 10 = c2, the riskiest first
    assert s.pl.plan(P, np.zeros(5)).views == []                                # no probing chases an unattainable target
    ok = ProbeSession(rig, _toy_lib(rig), _StubReader(), shared_error_floor=1e-5, board_error_floor=1e-6, prune=None)
    ok.P = np.where(np.arange(13)[None, :] == 0, 1 - 12e-9, 1e-9) * np.ones((64, 1))
    assert ok.certify()["certified"]


def test_profile_flag_prefers_low_elevation_for_type_ambiguous_squares(rig):
    n = 2
    px = np.full((n, 64), 100.0)
    el = np.array([np.full(64, 80.0), np.full(64, 25.0)])
    lib = PP.Library(np.zeros((n, 5)), np.tile(np.eye(4), (n, 1, 1)), px, el, np.full((n, 64), 150.0), np.ones((n, 64)))
    P = np.full((64, 13), 1e-6); P[:, 3] = 0.5; P[:, 5] = 0.5 - 12e-6          # bishop vs queen on every square
    P /= P.sum(1, keepdims=True)
    off = PP.ProbePlanner(rig, lib, target=0.99999)
    on = PP.ProbePlanner(rig, lib, target=0.99999, prefer_profile=True)
    assert on.plan(P, np.zeros(5), max_views=1).views == [1]                   # the profile view first
    assert off.plan(P, np.zeros(5), max_views=1).views == [0]                  # without the flag the two views tie on gain (equal px and visibility): the flag breaks the tie
    assert on._profile_weights(P)[1, 0] > on._profile_weights(P)[0, 0]


def test_measured_table_drops_in():
    tab = PP.ObsModel.from_table([50, 100], [30, 60], np.array([[.2, .1, .05], [.1, .05, .02], [.05, .02, .01]]))
    e = tab.eta(np.array([40.0, 120.0]), np.array([20.0, 70.0]))
    assert e[0] == pytest.approx(0.2) and e[1] == pytest.approx(0.01)


# ---- percep-model's fusion is the one implementation --------------------------------------------------------------
def test_update_with_read_equals_the_shared_fuse():
    from ik_chess.perception import reader_bridge as RB
    rng = np.random.default_rng(0)
    P = rng.dirichlet(np.ones(13), 64); R = rng.dirichlet(np.ones(13), 64); w = rng.random(64)
    pr = np.full(13, 1 / 13)
    old = P * (R / pr) ** (0.7 * w[:, None]); old /= old.sum(1, keepdims=True)
    assert np.allclose(PP.update_with_read(P, R, w, 0.7), old, atol=1e-6)      # fuse() clips probabilities at 1e-9, hence not bit-exact
    assert np.allclose(RB.fuse_update(P, R, w, 0.7), old, atol=1e-6)


def test_modelled_reader_runs_a_session_end_to_end(rig):
    from ik_chess.perception.api import ProbeSession
    from ik_chess.perception.reader_bridge import ModelledReader
    s = ProbeSession(rig, _toy_lib(rig), ModelledReader(tau=0.7), shared_error_floor=1e-5, prune=None)
    R = np.full((64, 13), 1e-4); R[:, 0] = 1 - 12e-4
    s.views = [(R, "overhead", np.ones(64)), (R, "diagonal", np.ones(64))]
    P = s._fuse()
    assert P.shape == (64, 13) and np.allclose(P.sum(1), 1)
    poses = s.plan_probe(P, np.zeros(5), max_views=3)
    assert isinstance(poses, list)


def test_real_reader_not_ready_is_loud(rig):
    from ik_chess.perception.reader_bridge import ReaderBridge, ReaderNotReady
    import pytest as _p
    with _p.raises(ReaderNotReady):
        ReaderBridge().read_views([])


# ---- structured reader model (percep-model's measured error structure) -----------------------------------------------------------------
def test_channel_matches_measured_structure():
    from ik_chess.perception import reader_model as RM
    ch = RM.ReaderChannel()
    assert np.allclose(ch.C.sum(1), 1) and (np.diag(ch.C) == 0).all()
    assert ch.mean_err == pytest.approx(5.4e-3, rel=0.05)                                  # measured per-square error
    assert ch.err[0] < 1e-3 and ch.err[11] > 0.08 and ch.err[5] > 0.05                        # empty squares almost never wrong; q and Q often
    k = RM.CLS.index("k")
    assert ch.C[RM.CLS.index("q")].argmax() == k and ch.C[RM.CLS.index("Q")].argmax() == RM.CLS.index("K")      # q>k, Q>K are the top confusions
    assert np.allclose(ch.post.sum(1), 1)


def test_clustering_calibration_reproduces_the_exact_rate():
    from ik_chess.perception import reader_model as RM
    ch = RM.ReaderChannel()
    S = RM.StructuredSensor(shared=0.0, channel=ch)
    rng = np.random.default_rng(1)
    ex = 0
    for _ in range(600):
        t = rng.choice(13, 64, p=ch.freq)
        S.begin(t, rng)
        ex += (S.read(np.ones(64)).argmax(1) == t).all()
    assert 0.73 < ex / 600 < 0.82                                                           # measured 77.1% (independent would be 70.6%)


def test_shared_errors_repeat_across_views_and_independent_ones_do_not():
    from ik_chess.perception import reader_model as RM
    ch = RM.ReaderChannel()
    rng = np.random.default_rng(2)
    def both_wrong_same(s):
        S = RM.StructuredSensor(shared=s, channel=ch)
        n = 0
        for _ in range(400):
            t = rng.choice(13, 64, p=ch.freq)
            S.begin(t, rng)
            a, b = S.read(np.ones(64)).argmax(1), S.read(np.ones(64)).argmax(1)
            n += ((a != t) & (a == b)).sum()
        return n
    assert both_wrong_same(0.6) > 5 * max(both_wrong_same(0.0), 1)


def test_structured_gain_prefers_the_confusable_pair():
    from ik_chess.perception import reader_model as RM
    ch = RM.ReaderChannel()
    L = ch.likelihood(np.ones(64))
    P = np.full((64, 13), 1e-4)
    P[0, RM.CLS.index("q")] = P[0, RM.CLS.index("k")] = 0.5
    P[1, 0] = 0.5; P[1, RM.CLS.index("p")] = 0.5
    P /= P.sum(1, keepdims=True)
    g = PP.expected_accuracy_after_ch(P, L, np.ones(64), 1.0) - P.max(1)
    assert g[0] > 0 and g[1] > 0
    assert (g >= -1e-12).all()


# ---- board-level cap and latent board hardness --------------------------------------------------------------------------------
def test_default_board_floor_is_the_measured_single_view_error_and_blocks_certification(rig):
    from ik_chess.perception.api import ProbeSession
    s = ProbeSession(rig, _toy_lib(rig), _StubReader(), shared_error_floor=1e-6, prune=None)
    assert s.board_floor == pytest.approx(0.2292, abs=1e-3) == pytest.approx(PP.MEASURED_BOARD_ERROR_SINGLE_VIEW, abs=1e-12) or abs(s.board_floor - PP.MEASURED_BOARD_ERROR_SINGLE_VIEW) < 1e-12
    s.P = np.where(np.arange(13)[None, :] == 0, 1 - 12e-9, 1e-9) * np.ones((64, 1))
    c = s.certify()
    assert not c["certified"] and c["evidence_conf"] > 0.99 and c["conf"] < 0.78 and "board floor" in c["reason"]
    for bad in (0, 0.0, 1.0, "x"):
        with pytest.raises(ValueError):
            ProbeSession(rig, _toy_lib(rig), _StubReader(), shared_error_floor=1e-6, board_error_floor=bad, prune=None)


def test_certified_conf_takes_the_minimum_of_the_caps():
    P = np.full((64, 13), 1e-9); P[:, 0] = 1 - 12e-9
    assert PP.certified_conf(P, 0.0, 0.0) > 0.999
    assert PP.certified_conf(P, 0.0, 0.2) == pytest.approx(0.8)
    assert PP.certified_conf(P, 1e-3, 0.0) == pytest.approx((1 - 1e-3) ** 64)


def test_hardness_posterior_is_calibrated_single_view_and_disagreement_lowers_confidence():
    from ik_chess.perception import board_certify as BC
    from ik_chess.perception import reader_model as RM
    ch = RM.ReaderChannel()
    H = BC.HardnessPosterior(ch, k=0.5, shared=0.0)
    S = RM.StructuredSensor(shared=0.0, channel=ch)
    rng = np.random.default_rng(0)
    conf, ex, prod = [], [], []
    for _ in range(400):
        t = rng.choice(13, 64, p=ch.freq); S.begin(t, rng); R = S.read(np.ones(64)); r = S.last_reads.copy()
        out = H.certify([r], [np.ones(64)], [1.0])
        conf.append(out["conf"]); ex.append((out["marg"].argmax(1) == t).all()); prod.append(np.prod(R.max(1)))
    assert abs(np.mean(conf) - np.mean(ex)) < 0.06                       # calibrated against the generating model (the product rule is not: it is below the exact rate here)
    t = rng.choice(13, 64, p=ch.freq)
    r2 = t.copy(); r2[5] = (t[5] + 1) % 13
    agree = H.certify([t, t], [np.ones(64)] * 2, [1, 1]); dis = H.certify([t, r2], [np.ones(64)] * 2, [1, 1])
    assert dis["conf"] < agree["conf"] and dis["m_mean"] > agree["m_mean"]   # a disagreement raises the inferred board hardness and lowers the confidence


def test_per_source_board_floors_are_ordered_and_valid():
    f = PP.BOARD_ERROR_BY_SOURCE
    assert f["in_distribution_local_val"] < f["unseen_fenit"] < f["unseen_chessq30"] < 1.0
    assert all(0.0 < v < 1.0 for v in f.values()) and f["in_distribution_local_val"] == PP.MEASURED_BOARD_ERROR_SINGLE_VIEW
