"""#322 acceptance gate, narrow and fast: with Jack's wrist camera in the plan by DEFAULT (the sim default since #234), the EXTENDED arm carries the e7 pawn to e5 and leaves it upright on the square.
The full-session tests (test_session, test_retry_real_state, test_cli) fail on this today; bisect: the camera BOX in the planner's clearance model is the trigger (no camera, or the mass without the box, passes):
the box confines the wrist roll to -55..0 deg, the plan is 320 ticks instead of 472, and pawn b_P_3 ends within 2 mm of e7 although the bookkeeping says e5. Strict xfail naming #322: it must turn green
when that is fixed (and then the xfail marker goes). Run from ik_chess/: python -m pytest real/tests/test_camera_plan.py -q"""
import os

os.environ.setdefault("MUJOCO_GL", "osmesa")
import chess
import numpy as np
import pytest

from real.driver import MockDriver
import real.tests.test_session as T


@pytest.mark.xfail(strict=True, reason="#322: the default camera box steers the extended-arm e7e5 (team set) to a roll window where the pawn is not carried")
def test_extended_arm_e7e5_with_the_default_camera_delivers_the_pawn_upright_to_e5():
    s0 = T.sess(T.DRY)
    s = T.sess(T.FULL, MockDriver(s0.ready, lag=1.0, piece_jaw=0.15), input_fn=lambda p: "y")
    board, mv = T.AFTER_E4, chess.Move.from_uci("e7e5")
    rest = s.plan_to_rest(board)
    q0 = s.q_now() if rest is None else np.asarray(rest.traj[-1], float)
    plan = s.twin.plan_move(board, mv, q0, None)
    assert plan.ok, plan.why
    w = s.twin.w
    pawn = next(n for n in w.names if w.where.get(n) == ("sq", "e5"))
    xy_err = float(np.linalg.norm(w.pos(pawn)[:2] - np.asarray(w.L.square_xy("e5"))))
    R = w.d.xmat[w.bid[pawn]].reshape(3, 3)
    tilt = float(np.degrees(np.arccos(np.clip(R[2, 2], -1.0, 1.0))))
    assert xy_err < 0.004, f"{pawn} is {1000 * xy_err:.1f} mm from e5"
    assert tilt < 5.0, f"{pawn} is tilted {tilt:.0f} deg"
