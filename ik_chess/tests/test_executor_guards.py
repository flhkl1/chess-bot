"""Executor guards: (1) a joint that cannot follow its command freezes the arm and fails loudly (never keep commanding the other joints),
(2) a trajectory the torque check cannot make feasible is refused, not stretched to tens of seconds and executed.
Run from ik_chess/: python -m pytest tests/test_executor_guards.py -q"""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.arm import TorqueModel  # noqa: E402
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Fail, Skills  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402


def _world():
    L = layout_for(0.040, "extended", two_robots=True)
    w = SimWorld(L, seed=1, arm="extended")
    w.reset_arms()
    return w, Skills(w, 0, log=lambda *a: None)


def test_tracking_error_freezes_and_fails():
    w, mo = _world()
    lift_act = w.meta["robots"][0]["act"][1]
    w.m.actuator_forcerange[lift_act] = [-0.005, 0.005]          # the shoulder lift cannot move: it saturates at ~0
    q0 = mo.srv.q_cmd.copy()
    q1 = q0.copy()
    q1[1] += 0.9
    q1[0] += 0.6
    with pytest.raises(Fail) as e:
        mo._go([q0, q1])
    assert e.value.phase == "tracking"
    # frozen: the command equals where the arm is, so the pan (which could move) is not driven on
    assert np.abs(mo.srv.q_cmd[:5] - mo.srv.q()[:5]).max() < 1e-6
    assert all(abs(w.d.ctrl[a] - mo.srv.q()[i]) < 1e-6 for i, a in enumerate(w.meta["robots"][0]["act"][:5]))


def test_infeasible_torque_is_refused_not_stretched(monkeypatch):
    w, mo = _world()
    monkeypatch.setattr(TorqueModel, "ratio", lambda self, t, q: np.full(len(t), 50.0))      # no retiming can satisfy this
    q0 = mo.srv.q_cmd.copy()
    q1 = q0.copy()
    q1[1] += 0.5
    t0 = w.clock.t
    with pytest.raises(Fail) as e:
        mo._go([q0, q1])
    assert e.value.phase == "torque"
    assert w.clock.t - t0 < 0.5, "the arm moved although the trajectory was refused"
    assert np.abs(mo.srv.q()[:5] - q0[:5]).max() < 0.02
