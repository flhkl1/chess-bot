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

    def __init__(self, q0, joint=2, step=0.002, lag=0.9, **kw):
        super().__init__(q0, lag=lag, **kw)
        self.joint, self.step = joint, step
        self.history = []

    def send_q(self, q6):
        q6 = np.asarray(q6, float)
        self.sent.append(q6.copy())
        self.cmd = q6
        new = self.q + self.lag * (q6 - self.q)
        j = self.joint
        new[j] = self.q[j] + np.clip(q6[j] - self.q[j], -self.step, self.step)
        if self.piece_jaw is not None:
            new[5] = max(new[5], self.piece_jaw)
        self.q = new
        self.history.append(self.q.copy())


def _two_joint_ramp(n=100, dq=0.5):
    t = np.zeros((n, 6))
    t[:, 1] = np.linspace(0, dq, n)
    t[:, 2] = np.linspace(0, dq, n)
    t[:, 5] = 0.3
    return t


def pts(q5):
    """A stand-in for twin.points_of: two points, one carried by the shoulder-lift joint and one by the elbow (0.3 m lever each)."""
    return np.array([[0.3 * q5[1], 0.0, 0.0], [0.0, 0.3 * q5[2], 0.0]])


def test_one_slow_joint_aborts_without_pacing():
    traj = _two_joint_ramp()
    d = RateLimitedDriver(traj[0])
    with pytest.raises(SafetyAbort, match="tracking"):
        make(d).run(plan_of(traj))


def test_pacing_slows_every_joint_together_and_stays_on_the_path():
    """The failed elbow run: one joint far behind while the others kept to schedule (the arm left the collision-checked path). With the synchronised slowdown the schedule slows for the
    slow joint, the joints' progress along the path stays together (deviation under the bound), the move completes and nothing aborts."""
    traj = _two_joint_ramp()
    d = RateLimitedDriver(traj[0])
    r = make(d, points_of=pts, pace_mm=3.0)
    r.run(plan_of(traj))
    h = np.array(d.history)
    frac1, frac2 = h[:, 1] / 0.5, h[:, 2] / 0.5
    assert np.abs(frac1 - frac2).max() < 0.12, f"joint progress differs by {np.abs(frac1 - frac2).max():.2f}: the arm left the planned path"
    assert abs(h[-1, 2] - 0.5) < 0.02 and abs(h[-1, 1] - 0.5) < 0.02
    assert r.paced_s > 0.5, "the schedule never slowed"
    assert r.max_dev_mm < 3.0 + 9.0, f"deviation {r.max_dev_mm:.1f} mm"     # the bound plus what one tick of the slowest joint adds


def test_pacing_is_continuous_not_hold_and_resume():
    """The schedule rate changes by small steps (no stop-go): the commanded index never repeats and never jumps by more than one tick."""
    traj = _two_joint_ramp()
    d = RateLimitedDriver(traj[0])
    make(d, points_of=pts, pace_mm=3.0).run(plan_of(traj))
    sent = np.array(d.sent)[:, 1]
    steps = np.diff(sent[:int(np.argmax(sent >= sent.max() - 1e-12)) + 1])      # up to the end of the schedule (after it the last pose is simply held while the arm settles)
    assert (steps > 0).all(), "the command stopped (hold-and-resume)"
    assert steps.max() <= (traj[1, 1] - traj[0, 1]) * 1.001


def test_pacing_gives_up_to_the_tracking_abort_when_a_joint_never_follows():
    traj = _two_joint_ramp(n=300, dq=1.0)
    d = MockDriver(traj[0], fail_after=30)
    with pytest.raises(SafetyAbort, match="(tracking|does not follow|cross-track)"):
        make(d, points_of=pts, pace_mm=3.0, pace_giveup=1.0).run(plan_of(traj))
    assert d.holds == 1


def test_bound_is_half_the_planned_clearance():
    """A plan that is tight (2 mm clearance) paces at 1 mm deviation (the floor); a roomy one at the 3 mm cap."""
    traj = _two_joint_ramp(n=60, dq=0.1)
    tight, roomy = plan_of(traj), plan_of(traj)
    tight.clear_m, roomy.clear_m = np.full(60, 0.002), np.full(60, 0.05)
    r = make(MockDriver(traj[0]), points_of=pts, pace_mm=3.0)
    assert r._bound_mm(tight, 10.0) == 1.0
    assert r._bound_mm(roomy, 10.0) == 3.0
    mid = plan_of(traj)
    mid.clear_m = np.full(60, 0.005)
    assert abs(r._bound_mm(mid, 10.0) - 2.5) < 1e-9


def test_per_joint_speed_cap_rejects_and_retime_slows_the_whole_plan():
    """The team's elbow sweep (#141): 2.8-11.4 deg/s passes, 23.8 deg/s stalled. A per-joint cap rejects a faster plan, and retime slows the WHOLE plan (path unchanged) until the elbow is inside it."""
    from real.safety import retime
    traj = _two_joint_ramp(n=100, dq=0.5)          # 0.5 rad in 1.98 s = 14.5 deg/s on joints 1 and 2
    l = lim()
    l.joint_speed = np.deg2rad(np.array([0, 0, 11.4, 0, 0.0]))
    assert any("joint 2 speed" in b for b in validate_trajectory(traj, DT, l, tcp))
    assert not any("joint 1 speed" in b for b in validate_trajectory(traj, DT, l, tcp))
    plan2, scale = retime(plan_of(traj), l, 1.0)
    assert scale < 0.82 and np.array_equal(plan2.traj, traj)
    assert validate_trajectory(traj, DT, l, tcp, time_scale=scale) == []
    l.joint_speed = None
    assert validate_trajectory(traj, DT, l, tcp) == []


def test_cross_track_backstop_aborts_and_holds():
    """A joint that stops following while pacing is still slowing the schedule: the deviation passes the hard limit before the give-up timer and the arm holds (never cuts torque)."""
    traj = _two_joint_ramp(n=300, dq=1.0)
    d = MockDriver(traj[0], fail_after=30)
    with pytest.raises(SafetyAbort, match="cross-track"):
        make(d, points_of=pts, pace_mm=3.0, pace_giveup=60.0, cross_track_mm=10.0).run(plan_of(traj))
    assert d.holds == 1


def test_preflight_refuses_on_status_or_a_dropped_torque_limit_and_nothing_moves():
    from real.safety import preflight
    traj = ramp()
    exp = {"elbow_flex": 1000, "shoulder_lift": 1000}
    d = MockDriver(traj[0])
    preflight(d, exp)                                              # healthy: passes
    d.status["elbow_flex"] = 0x20
    with pytest.raises(SafetyAbort, match="Status"):
        preflight(d, exp)
    d.status["elbow_flex"] = 0
    d.torque_limit["elbow_flex"] = 200                             # Protective_Torque 20 %: tripped (latched)
    with pytest.raises(SafetyAbort, match="Torque_Limit 200"):
        preflight(d, exp)
    r = make(d, preflight=lambda: preflight(d, exp))
    with pytest.raises(SafetyAbort, match="pre-flight"):
        r.run(plan_of(traj))
    assert d.sent == [] and d.holds == 0 or d.sent == []          # not a single command was sent
    d.torque_limit["elbow_flex"] = 1000
    make(d, preflight=lambda: preflight(d, exp)).run(plan_of(traj))
    assert len(d.sent) == len(traj)


def test_sag_compensation_changes_only_the_command():
    traj = ramp(n=40, dq=0.2)
    d = MockDriver(traj[0], lag=1.0)
    comp = lambda q: np.asarray(q, float) + np.array([0, 0.01, 0, 0, 0, 0])      # noqa: E731
    make(d, comp=comp).run(plan_of(traj))
    sent = np.array(d.sent)
    assert np.allclose(sent[:, 1] - traj[:, 1], 0.01) and np.allclose(sent[:, 2], traj[:, 2])


def test_stock_arm_default_speed_is_not_the_long_arm_default_and_a_92_deg_s_wrist_plan_is_slowed():
    """The first full-speed run asked the stock wrist for 92 deg/s (the long arm's 1.6 rad/s): overload, torque OFF. A stock config caps every joint at 0.8 rad/s; retime slows such a plan, validate refuses it."""
    from real.safety import retime
    cfg = Config(arm="stock")
    assert cfg.max_speed_rad_s == 0.8 and Config(arm="extended").max_speed_rad_s == 1.6
    l = Limits.from_config(cfg, LO5, HI5)
    traj = np.zeros((40, 6))
    traj[:, 3] = np.linspace(0, np.radians(92.0) * 39 * DT, 40)           # wrist flex at 92 deg/s
    assert any("joint speed" in b for b in validate_trajectory(traj, DT, l, tcp))
    p2, scale = retime(plan_of(traj), l, 1.0)
    assert scale < 0.55 and validate_trajectory(p2.traj, p2.dt, l, tcp, scale) == []
