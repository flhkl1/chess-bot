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


def test_commanded_trajectory_never_leaves_the_waypoint_path():
    """g004 ply 3: the commanded pan swung to +7.4 rad and back while the planned path was a safe arc (the smoothing spline overshoots on an ill-conditioned path:
    dense runs next to a long jump). Whatever the path, the commanded joints stay within 0.1 rad of the piecewise-linear waypoint path."""
    w, mo = _world()
    q0 = mo.srv.q_cmd.copy()
    pts = [q0.copy()]
    for i in range(30):                       # a dense cluster: tiny steps (the lift-off column)
        q = pts[-1].copy(); q[1] -= 1e-4
        pts.append(q)
    for lift in np.linspace(0, 1, 3)[1:]:     # then a long, nearly pan-only jump
        q = pts[-1].copy(); q[0] += 1.4; q[1] += 0.02 * lift
        pts.append(q)
    for i in range(25):                       # and another dense cluster
        q = pts[-1].copy(); q[2] += 1e-4
        pts.append(q)
    cmd = []
    mo.srv.tick = lambda q6: cmd.append(np.asarray(q6, float).copy())
    mo.srv.q_cmd = q0.copy()
    try:
        mo.srv.run_mj(pts)
    except Exception:
        pass
    cmd = np.array(cmd)
    P = np.array(pts)
    S = np.concatenate([[0], np.cumsum(np.abs(np.diff(P, axis=0))[:, :5].max(1))])
    # every commanded sample lies near the waypoint path: distance to the nearest point of the dense piecewise-linear path
    dense = np.stack([np.interp(np.linspace(0, S[-1], 4000), S, P[:, j]) for j in range(6)], -1)
    worst = max(float(np.abs(dense[:, :5] - c[:5]).max(1).min()) for c in cmd[::3])
    assert worst < 0.1, f"commanded trajectory left the waypoint path by {worst:.2f} rad"
    assert np.abs(cmd[:, 0]).max() < np.abs(P[:, 0]).max() + 0.1, "commanded pan beyond the waypoint range"
