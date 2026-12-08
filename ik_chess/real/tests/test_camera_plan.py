"""#322 acceptance gate, narrow and fast: with Jack's wrist camera in the plan by DEFAULT (the sim default since #234), the long arm carries the e7 pawn to e5 and leaves it upright on the square.
The full-session tests (test_session, test_retry_real_state, test_cli) fail on this today; bisect: the camera BOX in the planner's clearance model is the trigger (no camera, or the mass without the box, passes):
the box confines the wrist roll to -55..0 deg, the plan is 320 ticks instead of 472, and pawn b_P_3 ends within 2 mm of e7 although the bookkeeping says e5. The strict xfail on #322 was removed when the test turned green (it XPASSed on GitHub, and passes locally with --runxfail, dibs 11888). Run from ik_chess/: python -m pytest real/tests/test_camera_plan.py -q"""
import os

os.environ.setdefault("MUJOCO_GL", "osmesa")
import chess
import numpy as np
import pytest

from real.driver import MockDriver
import real.tests.test_session as T


def test_long_arm_e7e5_with_the_default_camera_delivers_the_pawn_upright_to_e5():
    s0 = T.sess(T.DRY)
    s = T.sess(T.FULL, MockDriver(s0.ready, lag=1.0, piece_jaw=0.15), input_fn=lambda p: "y")
    board, mv = T.AFTER_E4, chess.Move.from_uci("e7e5")
    rest = s.plan_to_rest(board)
    # #537: start the move from the exact parking pose, not from the end of the go-home plan above (that end differs from HOME_Q by ~1e-9 rad depending on which path home was planned, and the placement error
    # of this marginal test (limit 4.0 mm; 3.84-4.00 mm on GitHub) is chaotic in the start pose). The limit is unchanged.
    q0 = np.asarray(s.home, float).copy()
    plan = s.twin.plan_move(board, mv, q0, None)
    assert plan.ok, plan.why
    w = s.twin.w
    pawn = next(n for n in w.names if w.where.get(n) == ("sq", "e5"))
    xy_err = float(np.linalg.norm(w.pos(pawn)[:2] - np.asarray(w.L.square_xy("e5"))))
    R = w.d.xmat[w.bid[pawn]].reshape(3, 3)
    tilt = float(np.degrees(np.arccos(np.clip(R[2, 2], -1.0, 1.0))))
    assert xy_err < 0.004, f"{pawn} is {1000 * xy_err:.1f} mm from e5"
    assert tilt < 5.0, f"{pawn} is tilted {tilt:.0f} deg"


# ---- #540: what a single place does, attempt by attempt --------------------------------------------------------------------------------------------------------------------------------------
# The retry (ik_chess.placement.replan_for_placement) judges every attempt by the distance of the pawn from e5 and keeps the best, so (a) an attempt must not depend on the attempts before it, and
# (b) the planner's idea of where the pawn sits in the jaws must be right: a 1.4 mm error there lands in every attempt (4-9 mm per attempt, best of 5 = 3.0-3.9 mm against the 4.0 mm limit, #540).
def _one_attempt(s, board, mv, avoid=()):
    """One placement attempt, no retry: plan e7e5 from the exact parking pose with the put-down headings `avoid` (rad) excluded -> (err_mm, pawn xyz, heading deg, hold_log entry)."""
    tw = s.twin
    tw.mo.avoid_place_yaws = tuple(avoid)
    try:
        with tw._own_jaw_mu():
            p = tw._plan_move_impl(board, mv, np.asarray(s.home, float).copy(), None)
    finally:
        tw.mo.avoid_place_yaws = ()
    assert p.ok, p.why
    w = tw.w
    pawn = next(n for n in w.names if w.where.get(n) == ("sq", "e5"))
    return float(p.result.err_mm), w.pos(pawn).copy(), tw.mo.place_log[-1]["yaw_deg"], dict(tw.mo.hold_log[-1])


@pytest.fixture(scope="module")
def attempts():
    board, mv = T.AFTER_E4, chess.Move.from_uci("e7e5")
    mk = lambda: T.sess(T.FULL, MockDriver(T.sess(T.DRY).ready, lag=1.0, piece_jaw=0.15), input_fn=lambda p: "y")
    sa = mk()
    a1 = _one_attempt(sa, board, mv)
    a2 = _one_attempt(sa, board, mv, (np.deg2rad(a1[2]),))        # the second attempt of a retry sequence: the first heading excluded, run on the session that already did attempt 1
    b2 = _one_attempt(mk(), board, mv, (np.deg2rad(a1[2]),))      # the same attempt on a FRESH session
    return a1, a2, b2


def test_a_retry_attempt_is_bit_identical_to_the_same_attempt_on_a_fresh_session(attempts):
    a1, a2, b2 = attempts
    assert a2[2] == b2[2] != a1[2], "the second attempt must use a different heading than the first"
    assert a2[0] == b2[0], f"attempt 2 lands {a2[0]!r} mm from e5 after attempt 1 but {b2[0]!r} mm on a fresh session: state carried from the first attempt"
    assert np.array_equal(a2[1], b2[1]), f"pawn pose differs: {a2[1]!r} vs {b2[1]!r}"


def test_the_pawns_believed_hold_pose_matches_where_it_sits_in_the_jaws(attempts):
    h = attempts[0][3]
    assert h["typ"] == "pawn"
    assert abs(h["axial_used_mm"]) < 0.5, f"the planner believes the pawn sits {h['axial_used_mm']} mm (along the jaw axis) from where it is in the jaws; the jaws' own gap says {h['axial_gap_mm']} mm"


# ---- #555: every black double push from the parking pose ------------------------------------------------------------------------------------------------------------------------------------------
# Only e7e5 and g7g5 worked: the stiff default servo sags 2-5 mm sideways (along the pad) at the grasp, so the pawn sat near a pad end and slid out of the jaws in the first 0.2 s of the carry
# (d7d5, h7h5, a7a5: 'verify_target: target not occupied', the pawn left 63 mm short, upright on its square), or the pad landed on it and the jaws closed on nothing (b7b5, c7c5, f7f5).
@pytest.mark.parametrize("uci", [f"{f}7{f}5" for f in "abcdfgh"])
def test_every_black_double_push_from_parking_delivers_the_pawn_upright(uci):
    s0 = T.sess(T.DRY)
    s = T.sess(T.FULL, MockDriver(s0.ready, lag=1.0, piece_jaw=0.15), input_fn=lambda p: "y")
    board, mv = T.AFTER_E4, chess.Move.from_uci(uci)
    plan = s.twin.plan_move(board, mv, np.asarray(s.home, float).copy(), None)
    assert plan.ok, f"{uci}: {plan.why}"
    w = s.twin.w
    pawn = next(n for n in w.names if w.where.get(n) == ("sq", uci[2:]))
    xy_err = float(np.linalg.norm(w.pos(pawn)[:2] - np.asarray(w.L.square_xy(uci[2:]))))
    R = w.d.xmat[w.bid[pawn]].reshape(3, 3)
    tilt = float(np.degrees(np.arccos(np.clip(R[2, 2], -1.0, 1.0))))
    assert xy_err < 0.004, f"{pawn} is {1000 * xy_err:.1f} mm from {uci[2:]}"
    assert tilt < 5.0, f"{pawn} is tilted {tilt:.0f} deg"
