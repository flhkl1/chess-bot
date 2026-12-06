"""#478: IK_RUNNER_FEATURES=1 (the runner's sag feed-forward + droop trim, long arm) must pull a held pose toward the plan under the realistic servo; IK_WRIST_LOOK=oracle's OracleLook must cancel the arm's own error."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.restpose import make_world  # noqa: E402

Q = np.array([0.1, 0.3, 1.0, -1.2, 0.0, 0.0])


def _hold_error_mm(monkeypatch, features):
    monkeypatch.setenv("IK_REAL_SERVO", "1")
    monkeypatch.delenv("IK_SERVO", raising=False)
    monkeypatch.delenv("IK_CALIB_ERR", raising=False)
    if features:
        monkeypatch.setenv("IK_RUNNER_FEATURES", "1")
    else:
        monkeypatch.delenv("IK_RUNNER_FEATURES", raising=False)
    w = make_world(arm="long", square=0.057, border=0.025, two_robots=False)
    s = w.srv
    s.set_pose(Q)
    for _ in range(300):
        s.tick(Q)
    return float(np.linalg.norm(s._fk_tcp(s.q()) - s._fk_tcp(Q)) * 1000), s


def test_runner_features_reduce_the_standing_error(monkeypatch):
    off, s_off = _hold_error_mm(monkeypatch, False)
    assert s_off._rf is None
    on, s_on = _hold_error_mm(monkeypatch, True)
    assert s_on._rf is not None
    assert off > 1.0, off                       # the realistic servo leaves a standing error to compensate
    assert on < 0.6 * off, (on, off)


def test_oracle_look_cancels_the_arm_error(monkeypatch):
    _, s = _hold_error_mm(monkeypatch, False)
    w = s_world = None
    from ik_chess.vision import OracleLook

    class W:
        def __init__(self, xy): self.xy = np.array(list(xy) + [0.0])
        def pos(self, n): return self.xy
    true_xy = s._fk_tcp(Q)[:2] + np.array([0.004, -0.003])           # a piece 5 mm from where the plan aims
    look = OracleLook(W(true_xy), sigma_mm=0.0)
    mo = type("M", (), {"srv": s})()
    est, sc = look(mo, "p", true_xy)
    # the tip is physically where it is (lag), so the estimate = truth + (plan tip - actual tip): the shift the descent must make
    err = s._fk_tcp(s.q_cmd)[:2] - s._fk_tcp(s.q() + s.calib_off)[:2]
    assert np.allclose(est, true_xy + err, atol=1e-9)
