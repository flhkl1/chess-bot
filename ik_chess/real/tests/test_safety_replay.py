import numpy as np
import pytest

from real.config import Config
from real.driver import MockDriver
from real.replay import Replayer
from real.safety import EStop, Limits, SafetyAbort, validate_trajectory
from real.twin import Plan

LO5, HI5 = np.full(5, -1.9), np.full(5, 1.9)
DT = 0.02


def tcp(q5):
    return np.array([0.0, 0.2, 0.1 + 0.01 * q5[1]])


def lim(**kw):
    l = Limits.from_config(Config(), LO5, HI5)
    for k, v in kw.items():
        setattr(l, k, v)
    return l


def ramp(n=100, dq=0.5, j=1):
    t = np.zeros((n, 6))
    t[:, j] = np.linspace(0, dq, n)
    t[:, 5] = -0.17
    t[:, 5] = 0.3
    return t


def test_ok_trajectory_passes():
    assert validate_trajectory(ramp(), DT, lim(), tcp) == []


def test_joint_limit_step_speed_workspace_rejected():
    assert any("out of limits" in b for b in validate_trajectory(ramp(dq=2.5, n=2000), DT, lim(), tcp))
    jump = ramp(); jump[50:, 1] += 0.5
    assert any("step" in b for b in validate_trajectory(jump, DT, lim(), tcp))
    assert any("speed" in b for b in validate_trajectory(ramp(n=30, dq=1.4), DT, lim(max_step=1.0), tcp))
    assert any("workspace" in b for b in validate_trajectory(ramp(), DT, lim(ws_xy=(0.5, 0.6, 0.0, 0.1)), tcp))
    nan = ramp(); nan[3, 2] = np.nan
    assert validate_trajectory(nan, DT, lim(), tcp)


def test_slow_time_scale_lowers_speed():
    t = ramp(n=40, dq=0.6)                         # 0.6 rad in 0.8 s = 0.75 rad/s
    l = lim(max_speed=0.3)
    assert validate_trajectory(t, DT, l, tcp, time_scale=1.0)
    assert validate_trajectory(t, DT, l, tcp, time_scale=0.25) == []


def test_hover_floor_and_gripper_lock():
    l = lim(z_floor=0.12, lock_gripper=0.3)
    assert any("floor" in b for b in validate_trajectory(ramp(), DT, l, tcp))
    g = ramp(); g[:, 5] = np.linspace(0.3, 1.0, len(g))
    assert any("gripper" in b for b in validate_trajectory(g, DT, lim(lock_gripper=0.3), tcp))


def plan_of(traj, ck=()):
    return Plan("t", traj, DT, list(ck))


def make(driver, **kw):
    t = [0.0]
    return Replayer(driver, lim(), tcp, EStop(use_keyboard=False, use_signal=False), sleep=lambda s: t.__setitem__(0, t[0] + s),
                    clock=lambda: t[0], log=lambda *a: None, **kw)


def test_replay_streams_every_tick_and_validates_first():
    traj = ramp()
    d = MockDriver(traj[0])
    make(d).run(plan_of(traj))
    assert len(d.sent) == len(traj)
    d2 = MockDriver(traj[0])
    with pytest.raises(SafetyAbort, match="rejected"):
        make(d2).run(plan_of(ramp(dq=2.5, n=2000)))
    assert d2.sent == []                       # nothing was moved


def test_start_pose_mismatch_rejected():
    d = MockDriver(ramp()[0] + 0.5)
    with pytest.raises(SafetyAbort, match="start pose"):
        make(d).run(plan_of(ramp()))
    assert d.sent == []


def test_estop_holds_and_stops():
    traj = ramp(n=300)
    d = MockDriver(traj[0])
    r = make(d)
    r.hooks.append(lambda kind, x: r.estop.trip() if kind == "tick" and x[0] == 20 else None)
    with pytest.raises(SafetyAbort, match="E-STOP"):
        r.run(plan_of(traj))
    assert len(d.sent) == 21 and d.holds == 1


def test_estop_file(tmp_path):
    f = tmp_path / "ESTOP"
    es = EStop(f, use_keyboard=False, use_signal=False)
    assert not es.tripped()
    f.write_text("x")
    with pytest.raises(SafetyAbort):
        es.check()


def test_tracking_error_aborts_when_blocked():
    traj = ramp(n=300, dq=1.0)
    d = MockDriver(traj[0], fail_after=30)
    with pytest.raises(SafetyAbort, match="tracking"):
        make(d).run(plan_of(traj))
    assert d.holds == 1 and len(d.sent) < 300


def test_grasp_checkpoint_miss_aborts_hit_passes():
    traj = ramp(n=60)
    traj[:, 5] = np.linspace(0.8, 0.1, 60)       # jaw closes to the squeeze angle 0.1
    ck = [(59, 0.1, "grasp P")]
    hit = MockDriver(traj[0], piece_jaw=0.4)      # a piece keeps the jaw open at 0.4
    assert make(hit).run(plan_of(traj, ck))[0][1] is True
    miss = MockDriver(traj[0])
    with pytest.raises(SafetyAbort, match="closed on nothing"):
        make(miss).run(plan_of(traj, ck))
    assert miss.holds == 1


def test_timeout():
    traj = ramp(n=300)
    d = MockDriver(traj[0])
    t = [0.0]
    r = Replayer(d, lim(), tcp, EStop(use_keyboard=False, use_signal=False), segment_timeout=1.0,
                 sleep=lambda s: t.__setitem__(0, t[0] + s), clock=lambda: t[0], log=lambda *a: None)
    # Deadline uses the real monotonic clock; emulate slowness with a slow sleep
    import time as _t
    r.sleep = lambda s: _t.sleep(0.01)
    with pytest.raises(SafetyAbort, match="timeout"):
        r.run(plan_of(traj))


def _path(a, b, n=400):
    t = np.zeros((n, 6)); t[:, 5] = 0.3
    t[:, 1] = np.linspace(a, b, n)
    return t


def test_start_outside_joint_range_may_only_move_back_in():
    lo = lim().lo[1]                                         # -1.9 + margin
    assert validate_trajectory(_path(lo - 0.15, 0.0), DT, lim(), tcp) == []                       # recovers into range
    assert any("out of limits" in b for b in validate_trajectory(_path(lo - 0.15, lo - 0.25), DT, lim(), tcp))   # further out
    assert any("out of limits" in b for b in validate_trajectory(_path(lo - 0.15, lo - 0.05), DT, lim(), tcp))   # never gets in
    back_out = np.vstack([_path(lo - 0.15, 0.0), _path(0.0, lo - 0.05)])
    assert any("out of limits" in b for b in validate_trajectory(back_out, DT, lim(), tcp))      # in, then out again


def test_start_outside_workspace_box_may_only_approach_and_must_end_inside():
    box = dict(ws_z=(0.095, 0.105))                          # tcp z = 0.1 + 0.01 * q1: inside for |q1| <= 0.5
    assert validate_trajectory(_path(1.0, 0.0), DT, lim(**box), tcp) == []                       # comes into the box
    assert any("workspace" in b for b in validate_trajectory(_path(1.0, 2.0), DT, lim(**box), tcp))   # moves away (> 5 mm)
    assert any("workspace" in b for b in validate_trajectory(_path(1.5, 0.8), DT, lim(**box), tcp))   # never reaches it
    assert any("workspace" in b for b in validate_trajectory(_path(0.0, 1.0), DT, lim(**box), tcp))   # starts inside, leaves


class RateLimitedDriver(MockDriver):
    """One joint (the elbow) can only move `step` rad per command: it falls behind a fast schedule, the others follow."""

    def __init__(self, q0, joint=2, step=0.002, **kw):
        super().__init__(q0, lag=0.9, **kw)
        self.joint, self.step = joint, step
        self.history = []

    def send_q(self, q6):
        q6 = np.asarray(q6, float)
        self.sent.append(q6.copy())
        self.cmd = q6
        new = self.q + self.lag * (q6 - self.q)
        j = self.joint
        new[j] = self.q[j] + np.clip(q6[j] - self.q[j], -self.step, self.step)
        self.q = new
        self.history.append(self.q.copy())


def _two_joint_ramp(n=100, dq=0.5):
    t = np.zeros((n, 6))
    t[:, 1] = np.linspace(0, dq, n)
    t[:, 2] = np.linspace(0, dq, n)
    t[:, 5] = 0.3
    return t


def test_one_slow_joint_aborts_without_pacing():
    traj = _two_joint_ramp()
    d = RateLimitedDriver(traj[0])
    with pytest.raises(SafetyAbort, match="tracking"):
        make(d).run(plan_of(traj))


def test_pacing_slows_every_joint_together_and_stays_on_the_path():
    """The failed elbow run: one joint far behind while the others kept to schedule (the arm left the collision-checked path). With the synchronised slowdown the schedule waits for the slow joint,
    so the joints' progress along the path stays together, the move completes and nothing aborts."""
    traj = _two_joint_ramp()
    d = RateLimitedDriver(traj[0])
    r = make(d, pace_lead=np.deg2rad(4.0), pace_hold=30.0)
    r.run(plan_of(traj))
    h = np.array(d.history)
    frac1, frac2 = h[:, 1] / 0.5, h[:, 2] / 0.5
    assert np.abs(frac1 - frac2).max() < 0.12, f"joint progress differs by {np.abs(frac1 - frac2).max():.2f}: the arm left the planned path"
    assert abs(h[-1, 2] - 0.5) < 0.02 and abs(h[-1, 1] - 0.5) < 0.02
    assert r.paced_s > 0.5, "the schedule never waited"


def test_pacing_gives_up_to_the_tracking_abort_when_a_joint_never_follows():
    traj = _two_joint_ramp(n=300, dq=1.0)
    d = MockDriver(traj[0], fail_after=30)
    with pytest.raises(SafetyAbort, match="tracking"):
        make(d, pace_lead=np.deg2rad(4.0), pace_hold=1.0).run(plan_of(traj))
    assert d.holds == 1
