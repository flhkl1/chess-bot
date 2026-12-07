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
