"""#478: calibration-error injection (IK_CALIB_ERR=<seed>): the arm's physical joints are offset from the planner's belief; the planner's encoder frame (Servo.q) is unchanged."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import calib_error  # noqa: E402
from ik_chess.restpose import make_world  # noqa: E402

Q = np.array([0.1, 0.3, 1.0, -1.2, 0.0, 0.0])      # a pose over the board for the long arm


def _hold(monkeypatch, seed):
    monkeypatch.setenv("IK_REAL_SERVO", "0")
    monkeypatch.setenv("IK_SERVO", "")
    if seed is None:
        monkeypatch.delenv("IK_CALIB_ERR", raising=False)
    else:
        monkeypatch.setenv("IK_CALIB_ERR", str(seed))
    w = make_world(arm="long", square=0.057, border=0.025, two_robots=False)
    s = w.srv
    s.set_pose(Q)
    for _ in range(100):
        s.tick(Q)
    return s


def test_off_by_default_physical_equals_belief(monkeypatch):
    s = _hold(monkeypatch, None)
    assert not s.calib_off.any()
    assert np.abs(s.q() - Q).max() < 0.01


def test_injected_offset_moves_the_tip_but_not_the_encoders(monkeypatch):
    s = _hold(monkeypatch, 3)
    assert s.calib_off[:5].any()
    assert np.abs(s.q() - Q).max() < 0.01                         # the planner's frame still reads its command: the residual is invisible to it
    phys = s.q() + s.calib_off
    tip_mm = np.linalg.norm(s._fk_tcp(phys) - s._fk_tcp(Q)) * 1000
    assert 1.0 < tip_mm < 40.0, tip_mm                              # tens of mm at most for 0.5 deg per joint on the long arm


def test_budget_is_dominated_by_measured_sources(monkeypatch):
    s = _hold(monkeypatch, None)
    b = calib_error.budget_mm(s, Q)
    assert 3.0 < b[next(iter(b))] < 15.0                            # joint residual line ~ the 7.5 mm leave-one-out it was derived from
    assert 15.0 < b["total (RSS, independent sources)"] < 25.0
