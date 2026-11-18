import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import chess
import numpy as np
import pytest

from real.config import Config
from real.driver import MockDriver
from real.safety import EStop, SafetyAbort
from real.session import DRY, FULL, HOVER, PlanFailed, Session
from real.tests.test_boardlayout import make_model

CFG = Config(arm="stock", clock=False)
BM = make_model("black", cx=0, cy=238.0, yaw_files=180.0, z=23.5)
AFTER_E4 = chess.Board("rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR b KQkq - 0 1")
NOSLEEP = lambda s: None  # noqa: E731


def sess(mode, driver=None, **kw):
    return Session(CFG, BM, mode, driver=driver, out=lambda *a: None, sleep=NOSLEEP,
                   estop=EStop(use_keyboard=False, use_signal=False), **kw)


def test_dry_run_never_builds_or_needs_a_driver():
    s = sess(DRY)
    rep = s.robot_move(AFTER_E4, chess.Move.from_uci("e7e5"))
    assert rep.plan.ok and not rep.executed
    with pytest.raises(ValueError):
        sess(DRY, driver=MockDriver(np.zeros(6)))
    with pytest.raises(ValueError):
        sess(FULL, driver=None)


def test_dry_run_does_not_import_lerobot():
    import sys
    assert not any(m == "lerobot" or m.startswith("lerobot.") for m in sys.modules)


def test_full_move_streams_to_mock_arm_and_verifies_by_operator():
    s0 = sess(DRY)
    d = MockDriver(s0.ready, lag=1.0, piece_jaw=0.35)
    s = sess(FULL, d, input_fn=lambda p: "y")
    rep = s.robot_move(AFTER_E4, chess.Move.from_uci("e7e5"))
    assert rep.executed and rep.verified and len(d.sent) > 500
    assert np.abs(d.read_q()[:5] - s.ready[:5]).max() < 0.1         # back at the ready pose


def test_full_move_aborts_when_jaw_closes_on_nothing():
    s0 = sess(DRY)
    d = MockDriver(s0.ready, lag=1.0)          # no piece in the jaws
    s = sess(FULL, d, input_fn=lambda p: "y")
    with pytest.raises(SafetyAbort, match="closed on nothing"):
        s.robot_move(AFTER_E4, chess.Move.from_uci("e7e5"))
    assert d.holds == 1


def test_impossible_move_plan_fails_before_any_command():
    s0 = sess(DRY)
    d = MockDriver(s0.ready, lag=1.0)
    s = sess(FULL, d, input_fn=lambda p: "y")
    with pytest.raises(Exception):
        s.robot_move(chess.Board(), chess.Move.from_uci("a7a5"))      # wrong side to move / illegal
    assert d.sent == []


def test_hover_mode_never_changes_gripper_and_stays_high():
    s0 = sess(DRY)
    d = MockDriver(s0.ready, lag=1.0)
    s = sess(HOVER, d)
    rep = s.robot_move(AFTER_E4, chess.Move.from_uci("e7e5"))
    sent = np.array(d.sent)
    assert rep.executed and rep.plan is None
    assert np.abs(sent[:, 5] - s0.ready[5]).max() < 1e-6
    z = np.array([s.twin.tcp_of(q[:5])[2] for q in sent[::10]])
    assert z.min() > s.twin.L.board_top + CFG.hover_height_m - 0.006


def test_slow_mode_caps_speed_and_stretches_time():
    s = sess(DRY, slow=True)
    assert s.scale <= 0.25
    d = MockDriver(sess(DRY).ready, lag=1.0, piece_jaw=0.35)
    s = sess(FULL, d, slow=True, input_fn=lambda p: "y")
    t = [0.0]
    s.replayer.sleep = lambda x: t.__setitem__(0, t[0] + x)
    s.replayer.clock = lambda: t[0]
    s.robot_move(AFTER_E4, chess.Move.from_uci("e7e5"))
    assert t[0] > 4 * 18.0 * 0.9           # the ~18 s plan took >= 4x as long


def test_hover_test_all_squares_dry():
    s = sess(DRY)
    s.hover_squares(AFTER_E4, ["a1", "h8", "e4"], empty=True, height=0.04)


def test_game_loop_with_scripted_inputs():
    it = iter(["e4", "d7d5", "q"])
    s = sess(DRY, input_fn=lambda p: next(it))
    board, reps = s.play_game()
    assert board.fullmove_number >= 2 and len(reps) == 1


def test_touch_verification_with_mock_arm_recovers_the_jogs():
    from real.touch import touch_verify
    s0 = sess(DRY)
    d = MockDriver(s0.ready, lag=1.0)
    # the operator moves the jaw 2 mm in +x at every corner: the true board is 2 mm further in +x than the model says
    it = iter(["x+2", "", "x+2", "", "x+2", ""])
    s = sess(FULL, d, input_fn=lambda p: next(it))
    new, rep = touch_verify(s, hover_mm=1.5)
    assert new is not None, rep
    assert abs(rep["shift_mm"][0] - 2.0) < 0.6 and abs(rep["shift_mm"][1]) < 0.6 and abs(rep["dz_mm"]) < 0.8
    assert abs(new.square_center("e4")[0] - BM.square_center("e4")[0] - 2.0) < 0.6


def test_touch_abort_returns_none():
    from real.touch import touch_verify
    d = MockDriver(sess(DRY).ready, lag=1.0)
    s = sess(FULL, d, input_fn=lambda p: "abort")
    new, rep = touch_verify(s)
    assert new is None and rep["aborted"]
