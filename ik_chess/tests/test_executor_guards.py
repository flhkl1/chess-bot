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


def test_tracking_error_freezes_and_fails(monkeypatch):
    """The arm does not follow its command (here: the measured joints are held 0.2 rad behind): after 5 ticks every joint is frozen where it is and the move fails loudly."""
    from ik_chess.arm import Servo
    w, mo = _world()
    q0 = mo.srv.q_cmd.copy()
    q1 = q0.copy()
    q1[0] += 0.9
    q1[2] -= 0.2                             # the forward rest (#319) puts the elbow at 1.5645 rad, 0.13 below its limit; offset away from the stop so the tracking guard, not the limit, is what's tested
    real_q = Servo.q
    state = {"lag": True}

    def lagging_q(self):
        q = real_q(self)
        if state["lag"]:
            q = q.copy()
            q[:5] -= 0.2                                 # the arm reads 0.2 rad behind where it is: it does not follow the planned trajectory
        return q
    monkeypatch.setattr(Servo, "q", lagging_q)
    with pytest.raises(Fail) as e:
        mo._go([q0, q1])
    assert e.value.phase == "tracking"
    # frozen: the command equals the pose the arm was measured at, and the actuator targets equal it too, so no joint keeps being driven on
    meas = mo.srv.q()
    assert np.abs(mo.srv.q_cmd[:5] - meas[:5]).max() < 1e-6
    assert all(abs(w.d.ctrl[a] - meas[i]) < 1e-6 for i, a in enumerate(w.meta["robots"][0]["act"][:5]))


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
        q = pts[-1].copy(); q[0] += 0.7; q[1] += 0.02 * lift
        pts.append(q)
    for i in range(25):                       # and another dense cluster
        q = pts[-1].copy(); q[2] += 1e-4
        pts.append(q)
    cmd = []
    mo.srv.tick = lambda q6: cmd.append(np.asarray(q6, float).copy())
    mo.srv._monitor = lambda q6, clear=None: None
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


def test_real_g004_gohome_waypoints():
    """The exact 67 waypoints of the g004 ply-3 press flush (lift-off column + go-home chain; identical from the pinned code and from HEAD,
    tests/fixtures/g004_gohome_*.npy). The OLD smoothing spline leaves the waypoint polyline by up to ~1 rad (wrist flex, 0.45 rad lift); the executor must not:
    the commanded stream stays within 0.1 rad of the polyline and inside the joint limits."""
    from ik_chess.traj import _spline
    P = np.load(Path(__file__).parent / "fixtures" / "g004_gohome_pin.npy")
    dq = np.abs(np.diff(P, axis=0))
    S = np.concatenate([[0], np.cumsum(dq[:, :5].max(1) + 0.3 * dq[:, 5])])
    sdn = np.linspace(0, S[-1], 600)
    lin = np.stack([np.interp(sdn, S, P[:, j]) for j in range(6)], -1)
    old = np.abs(_spline(S, P)(sdn) - lin).max()
    assert old > 0.3, f"the old smoother no longer reproduces the defect on the real waypoints (deviation {old:.2f} rad)"
    L = layout_for(0.057, "long", two_robots=True, border=0.015, piece_set="dgt_plastic_95")
    w = SimWorld(L, seed=4, arm="long", offset_frac=0.25, knight_tidy=True)
    w.reset_arms()
    mo = Skills(w, 1)
    srv = mo.srv
    srv.q_cmd = P[0].copy()
    cmd = []
    srv.tick = lambda q6: cmd.append(np.asarray(q6, float).copy())
    srv._monitor = lambda q6, clear=None: None                # tick is stubbed: the arm does not move, so the tracking monitor has nothing to measure
    srv.run_mj(list(P[1:]))
    C = np.array(cmd)
    dense = np.stack([np.interp(np.linspace(0, S[-1], 4000), S, P[:, j]) for j in range(6)], -1)
    worst = max(float(np.abs(dense[:, :5] - c[:5]).max(1).min()) for c in C[::3])
    assert worst < 0.1, f"commanded stream leaves the waypoint path by {worst:.2f} rad"
    lo, hi = srv._joint_limits()
    assert (C[:, :5] >= lo - 0.05).all() and (C[:, :5] <= hi + 0.05).all()


def test_command_outside_joint_range_is_refused():
    w, mo = _world()
    q0 = mo.srv.q_cmd.copy()
    q1 = q0.copy()
    q1[0] = 7.4                                # a pan command of +7.4 rad (the g004 trace)
    with pytest.raises(Fail) as e:
        mo._go([q0, q1])
    assert e.value.phase == "torque"
    assert np.abs(mo.srv.q()[:5] - q0[:5]).max() < 0.02


def test_tracking_rule_catches_the_g004_runaway_command():
    """Replay of the old pin trace (frames 640-760, white arm after the clock press): the measured pan stops at its limit (1.94 rad) while the command runs to +7.48 rad.
    The tracking-monitor rule (measured angle vs command lagging by more than 0.08 rad for consecutive samples) must fire early in the swing."""
    from ik_chess.arm import first_lag_violation
    d = np.load(Path(__file__).parent / "fixtures" / "g004_pin_ctrl_q.npz")
    err = np.abs(d["q"] - d["ctrl"]).max(1)
    i = first_lag_violation(err, limit=0.08, ticks=2)            # trace samples are 4 control ticks apart: 2 samples = 8 ticks > the monitor's 5
    assert i is not None, "the rule did not fire on the runaway command"
    assert d["ctrl"][:, 0].max() > 7.0 and d["q"][:, 0].max() < 2.0
    assert d["q"][i, 0] < 1.0, f"fired too late: the measured pan was already at {d['q'][i, 0]:.2f} rad"


def test_real_ill_conditioned_waypoints_do_not_overshoot():
    """The 67 waypoints that made the old smoother command pan to +7.5 rad (g004, border 0.015, press-flush go-home) WITH the pinned-weight mask the
    smoother received (tests/fixtures/g004_real_wp_782.npz, dumped by IK_DUMP_WP). The old smoother must overshoot by > 1 rad on it (else the cause is
    not understood), and the executor's commanded stream must stay within 0.1 rad of the waypoint path and the joint limits."""
    from ik_chess.traj import _spline
    z = np.load(Path(__file__).parent / "fixtures" / "g004_real_wp_782.npz")
    P, tight = z["pts"], z["tight"]
    dq = np.abs(np.diff(P, axis=0))
    S = np.concatenate([[0], np.cumsum(dq[:, :5].max(1) + 0.3 * dq[:, 5])])
    sdn = np.linspace(0, S[-1], 4000)
    lin = np.stack([np.interp(sdn, S, P[:, j]) for j in range(6)], -1)
    old = np.abs(_spline(S, P, tight=tight)(sdn) - lin).max()
    assert old > 1.0, f"the old smoother no longer reproduces the overshoot with the real mask (deviation {old:.2f} rad)"
    L = layout_for(0.057, "long", two_robots=True, border=0.015, piece_set="dgt_plastic_95")
    w = SimWorld(L, seed=4, arm="long", offset_frac=0.25, knight_tidy=True)
    w.reset_arms()
    srv = Skills(w, 1).srv
    srv.q_cmd = P[0].copy()
    cmd = []
    srv.tick = lambda q6: cmd.append(np.asarray(q6, float).copy())
    srv._monitor = lambda q6, clear=None: None
    srv.run_mj(list(P[1:]))
    C = np.array(cmd)
    worst = max(float(np.abs(lin[:, :5] - c[:5]).max(1).min()) for c in C[::3])
    assert worst < 0.1, f"commanded stream leaves the waypoint path by {worst:.2f} rad"
    assert np.abs(C[:, 0]).max() < 1.95


def test_tcp_monitor_is_cartesian_and_clearance_aware():
    """A TCP deviation of a few mm passes in free space (cap 60 mm) but freezes the arm when the planned clearance is barely above it (cap = clearance - 2 mm)."""
    from ik_chess.arm import TrackingError
    w, mo = _world()
    srv = mo.srv
    q = srv.q().copy()
    qp = q.copy()
    qp[1] += 0.03                                   # planned row differs from the measured pose
    d = float(np.linalg.norm(srv._fk_tcp(q[:5]) - srv._fk_tcp(qp[:5])))
    assert 0.003 < d < 0.025, d
    srv._lag_n = 0
    for _ in range(10):
        srv._monitor(qp, 0.5)                        # free space: passes
    srv._lag_n = 0
    with pytest.raises(TrackingError):
        for _ in range(10):
            srv._monitor(qp, d + 0.001)              # planned clearance 1 mm above the deviation: cap = clearance - 2 mm < deviation


def test_castle_rook_carry_does_not_dip_into_the_board():
    """O-O, rook carried to f1 next to the king (tests/fixtures/castle_rook_carry_wp.npz, the 47 waypoints run_mj received): a long slide-in segment at constant
    height (TCP 18 mm above the board) followed by the 8 mm steps of the lift column. The smoothing spline dips the TCP to 6 mm (the jaw touches the board at 6.9 mm)
    and the PCHIP interpolant to 10 mm; the executor refused the carry ('executed path is 2.6 mm from ...'). With a clearance check that is the jaw-to-board
    distance, the executor must find a stream that follows the polyline and does not refuse."""
    z = np.load(Path(__file__).parent / "fixtures" / "castle_rook_carry_wp.npz")
    P = z["pts"]
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=7, arm="long", offset_frac=0.10, knight_tidy=True)
    w.reset_arms()
    mo = Skills(w, 1, log=lambda *a: None)
    srv = mo.srv
    srv.q_cmd = P[0].copy()
    zb = w.L.board_top
    JAW_BOTTOM = 0.0069                                           # TCP height at which the moving jaw touches the board (debug run of the refused carry)
    srv.exec_check = lambda qs: [min(1.0, float(srv._fk_tcp(np.asarray(q))[2]) - zb - JAW_BOTTOM) for q in qs]
    cmd = []
    srv.tick = lambda q6: cmd.append(np.asarray(q6, float).copy())
    srv._monitor = lambda q6, clear=None: None
    srv.run_mj(list(P[1:]))                                       # must not raise TorqueInfeasible
    zs = np.array([float(srv._fk_tcp(c)[2]) - zb for c in cmd])
    assert zs.min() > JAW_BOTTOM + 0.0006, f"the commanded stream dips to {1000 * zs.min():.1f} mm above the board (jaw touches at {1000 * JAW_BOTTOM:.1f})"
