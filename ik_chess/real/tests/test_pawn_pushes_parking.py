"""#555: every black double push from the exact parking pose (long arm, default camera, jaw mu of the rig) delivers the pawn upright to its square. Slow tier: seven single places of 2-3 min each."""
import os

os.environ.setdefault("MUJOCO_GL", "osmesa")
import chess
import numpy as np
import pytest

from real.driver import MockDriver
import real.tests.test_session as T
from real.config import Config
from real.safety import EStop
from real.session import DRY, FULL, Session

# The along-pad slide (motion._seat_fixed_pad) is off for real-arm configs by default (it is a prediction of the twin's RealServo lag, streamed without feedback); this file opts in.
CFG_ON = Config(arm="long", setup=dict(T.TEAM_SET, pad_centre=True))


def _sess(mode, driver=None, **kw):
    return Session(CFG_ON, T.BM, mode, driver=driver, out=lambda *a: None, sleep=T.NOSLEEP, estop=EStop(use_keyboard=False, use_signal=False), **kw)


def test_a_default_real_config_leaves_the_along_pad_slide_off(monkeypatch):
    monkeypatch.delenv("IK_PAD_CENTRE", raising=False)
    import ik_chess.motion as M
    if M.PAD_CENTRE_ENV is not None:
        pytest.skip("IK_PAD_CENTRE is set in the environment")
    assert T.sess(T.DRY).twin.mo._pad_centre_on() is False
    assert _sess(DRY).twin.mo._pad_centre_on() is True


# ---- #555: every black double push from the parking pose ------------------------------------------------------------------------------------------------------------------------------------------
# Only e7e5 and g7g5 worked: the stiff default servo sags 2-5 mm sideways (along the pad) at the grasp, so the pawn sat near a pad end and slid out of the jaws in the first 0.2 s of the carry
# (d7d5, h7h5, a7a5: 'verify_target: target not occupied', the pawn left 63 mm short, upright on its square), or the pad landed on it and the jaws closed on nothing (b7b5, c7c5, f7f5).
@pytest.mark.parametrize("uci", [f"{f}7{f}5" for f in "abcdfgh"])
def test_every_black_double_push_from_parking_delivers_the_pawn_upright(uci):
    s0 = _sess(DRY)
    s = _sess(FULL, MockDriver(s0.ready, lag=1.0, piece_jaw=0.15), input_fn=lambda p: "y")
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
