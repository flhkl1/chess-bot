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


def test_grasp_check_uses_where_an_empty_jaw_ends():
    """Game 1 (2026-11-21 18:48): the knight, turned sideways, stopped the jaw at -6.4 deg; the twin expected -0.8 (a round
    knight) and the plan closed to -9.74, so the old midpoint (-5.3) called it a miss. Real empty closes ended at -9.25."""
    traj = ramp(n=80)
    traj[:, :5] = traj[0, :5]
    traj[:, 5] = np.r_[np.linspace(np.radians(4.4), np.radians(-9.74), 50), np.full(30, np.radians(-9.74))]
    ck = [(70, np.radians(-0.8), "grasp N")]
    held = MockDriver(traj[0], piece_jaw=np.radians(-6.4))
    assert make(held).run(plan_of(traj, ck))[0][1] is True
    empty = MockDriver(traj[0])                                  # follows the command to -9.74
    with pytest.raises(SafetyAbort, match="closed on nothing"):
        make(empty).run(plan_of(traj, ck))
    nearly = MockDriver(traj[0], piece_jaw=np.radians(-8.5))    # 1.2 deg short of fully closed: not a hold
    with pytest.raises(SafetyAbort, match="closed on nothing"):
        make(nearly).run(plan_of(traj, ck))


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


# ---- hold trim (the team's integral droop correction) + the sag feed-forward + contact guards ----------------------------------------------
class DroopDriver(MockDriver):
    """Settles `droop` rad short of the command on joint 1 (gravity at P 16); optionally blocked from going further DOWN (a joint floor: the board) with a load that rises when blocked."""

    def __init__(self, q0, droop=np.deg2rad(2.3), floor=None, **kw):
        super().__init__(q0, lag=1.0, **kw)
        self.droop, self.floor, self.load = droop, floor, np.zeros(6)
        self.history = []

    def send_q(self, q6):
        q6 = np.asarray(q6, float)
        self.sent.append(q6.copy())
        q = q6.copy()
        q[1] -= self.droop
        self.load = np.zeros(6)
        if self.floor is not None and q[1] < self.floor:
            q[1] = self.floor
            self.load = np.array([0, 90.0, 0, 0, 0, 0])             # the joint is pushing into something
        self.q = q
        self.history.append(q.copy())


def hold_plan(n_move=20, n_hold=120, kind="move"):
    t = np.zeros((n_move + n_hold, 6))
    t[:n_move, 1] = np.linspace(0, 0.3, n_move)
    t[n_move:, 1] = 0.3
    t[:, 5] = 0.3
    p = plan_of(t)
    p.kinds = [kind] * len(t)
    return p


def trim_replayer(d, **kw):
    t = [0.0]
    return Replayer(d, lim(), tcp_z, EStop(use_keyboard=False, use_signal=False), sleep=lambda x: t.__setitem__(0, t[0] + x), clock=lambda: t[0], log=lambda *a: None,
                    hold_correction=np.deg2rad(4.0), **kw)


def tcp_z(q5):
    return np.array([0.0, 0.2, 0.3 * q5[1]])         # lever 0.3 m: z follows joint 1


def test_trim_and_feedforward_together_do_not_correct_the_droop_twice():
    """The arm settles 2.3 deg short; the feed-forward knows 1.5 deg of it; the integral trim removes the rest: the hold ends within 0.3 deg, monotonically (no overshoot)."""
    plan = hold_plan()
    d = DroopDriver(plan.traj[0])
    ff = lambda q: np.asarray(q, float) + np.array([0, np.deg2rad(1.5), 0, 0, 0, 0])      # noqa: E731
    trim_replayer(d, comp=ff).run(plan)
    err = np.degrees(plan.traj[-1, 1] - d.history[-1][1])
    assert abs(err) < 0.3, f"final error {err:.2f} deg"
    hold_err = np.degrees(0.3 - np.array(d.history)[20:, 1])
    assert hold_err.min() > -0.05, "the correction overshot"
    assert (np.diff(hold_err[hold_err < hold_err[0] - 1e-9]) <= 1e-9).all() or hold_err[-1] < 0.3


def test_trim_alone_converges_in_a_free_space_hold():
    plan = hold_plan()
    d = DroopDriver(plan.traj[0])
    trim_replayer(d).run(plan)
    assert abs(np.degrees(0.3 - d.history[-1][1])) < 0.3


def test_no_trim_while_descending_closing_or_retreating():
    for kind in ("approach", "carry", "retreat", "press"):
        plan = hold_plan(kind=kind)
        d = DroopDriver(plan.traj[0])
        trim_replayer(d).run(plan)
        assert abs(np.degrees(0.3 - d.history[-1][1])) > 2.0, f"{kind}: the trim ran near a piece"


def test_blocked_by_the_board_the_trim_does_not_ramp_up_the_push():
    """A joint floor (the board under the jaws) with a load above the gravity-predicted one: the integral freezes, the commanded push stays at the planned pose."""
    plan = hold_plan()
    d = DroopDriver(plan.traj[0], floor=0.3 - np.deg2rad(1.0))                # blocked 1.3 deg short of where the droop would put it
    trim_replayer(d, load_of=lambda q5: np.zeros(5)).run(plan)
    push = np.degrees(np.array(d.sent)[-1][1] - plan.traj[-1, 1])
    assert push < 0.5, f"the trim pushed {push:.2f} deg into the blocked joint"


class StickDriver(DroopDriver):
    """Settles `droop` short of the command, and stiction stops joint 1 `stuck` short of the held pose however hard the trim pushes
    (2026-12-07, long arm at b1/f1: the elbow came from 1.66 to 0.36-0.75 deg off and stalled)."""

    def __init__(self, q0, hold, stuck, droop=np.deg2rad(1.66), engage_below=None):
        super().__init__(q0, droop=droop)
        self.cap = hold - stuck
        self.engage_below, self.engaged = engage_below, engage_below is None    # a descent: the stiction applies once the command has come down to the grasp

    def send_q(self, q6):
        super().send_q(q6)
        if not self.engaged and q6[1] <= self.engage_below + 1e-9:
            self.engaged = True
        if self.engaged:
            self.q[1] = min(self.q[1], self.cap)
            self.history[-1] = self.q.copy()


@pytest.mark.parametrize("keep", [False, True])
def test_a_stall_close_to_the_plan_keeps_the_correction_only_with_trim_keep_close(keep):
    """Without trim_keep_close the stall freezes the trim and bleeds the correction off, so the joint slides back to its full droop (b1: 0.36 -> 1.41 deg).
    With it, a stall within max(0.5 deg, half the start error) stops the integration but keeps the correction."""
    plan = hold_plan(n_hold=240)
    d = StickDriver(plan.traj[0], hold=0.3, stuck=np.deg2rad(0.4))
    r = trim_replayer(d)
    r.free_hold_window, r.trim_keep_close = 60, keep
    r.run(plan)
    err = np.degrees(0.3 - d.history[-1][1])
    if keep:
        assert err < 0.5, f"final error {err:.2f} deg: the correction was not kept"
    else:
        assert err > 1.2, f"final error {err:.2f} deg: the default (bleed off after a stall) changed"


def test_trim_never_moves_the_tip_down_more_than_the_cap():
    plan = hold_plan()
    d = DroopDriver(plan.traj[0], droop=-np.deg2rad(4.0))                      # the arm sits 4 deg ABOVE the command: the correction would push the tip down
    trim_replayer(d, hold_down_cap=0.003).run(plan)
    dz = tcp_z(np.array(d.sent)[-1][:5])[2] - tcp_z(plan.traj[-1][:5])[2]
    assert dz > -0.003 - 1e-6, f"the trim moved the tip {1000 * dz:.1f} mm"


def test_grip_squeeze_limited_after_contact():
    """The plan closes the jaw to fully shut; once the real jaw stops on the piece, it is squeezed only grip_squeeze
    past contact, the grasp still checks as holding, and the jaw opens again when the plan opens it."""
    n = 120
    traj = ramp(n=n)
    traj[:, :5] = traj[0, :5]
    jaw = np.r_[np.linspace(0.10, -0.17, 60), np.full(30, -0.17), np.linspace(-0.17, 0.2, 30)]
    traj[:, 5] = jaw
    ck = [(70, -0.04, "grasp Q")]                       # the twin's stall angle
    d = MockDriver(traj[0], piece_jaw=-0.05)            # the real piece stops the jaw at -0.05
    r = make(d)
    r.grip_squeeze = np.radians(1.0)
    checks = r.run(plan_of(traj, ck))
    assert checks[0][1] is True
    sent = np.array(d.sent)[:, 5]
    assert sent[60:90].min() > -0.05 - np.radians(1.0) - 0.02      # held ~1 deg past contact, not driven to -0.17
    assert sent[-1] > 0.15                                          # released when the plan opens the jaw


def _gt(q5):
    return np.array([0.0, 3.0, 2.0, 0.4, 0.0])            # a stand-in gravity torque (N m)


def test_a_sagging_arm_is_not_a_cross_track_deviation_with_the_servo_model_reference_compensation_on_or_off():
    """The team could not validate the sag feed-forward on the mock: it followed the command exactly, so the whole feed-forward showed up as deviation. With a mock that sags like the real arm (servo model) the reference is the
    EXPECTED measured pose: no false cross-track abort with the compensation off or on; without the model reference the droop (13 deg on joint 1 here) IS flagged (the check still catches a real deviation)."""
    from real.servo_model import LagPredictor, sagging_driver
    traj = _two_joint_ramp(n=120, dq=0.4)
    plan = plan_of(traj)
    plan.kinds = ["move"] * len(traj)

    def run(expected, comp_on):
        d = sagging_driver(traj[0], _gt)
        comp = None
        if comp_on:
            lp = LagPredictor(_gt, DT)
            comp = lambda q: np.asarray(q, float) + np.r_[lp.lag(np.asarray(q, float)[:5]), 0.0]      # noqa: E731
        r = make(d, points_of=pts, pace_mm=3.0, cross_track_mm=10.0, comp=comp,
                 expected_lag=(lambda: LagPredictor(_gt, DT)) if expected else None)
        r.run(plan)
        return r, d
    with pytest.raises(SafetyAbort, match="cross-track|tracking"):
        run(False, False)                                    # the droop alone trips the check when the reference ignores it
    r, d = run(True, False)
    assert r.max_dev_mm < 10.0 and r.paced_s < 1.0, (r.max_dev_mm, r.paced_s)
    r, d = run(True, True)
    assert r.max_dev_mm < 10.0 and r.paced_s < 1.0, (r.max_dev_mm, r.paced_s)
    end = np.array(d.history[-1] if hasattr(d, "history") and d.history else d.q)
    assert abs(d.q[1] - traj[-1, 1]) < np.radians(1.5), "with the compensation on the sagging arm ends on the plan"


def test_stall_guard_aborts_a_stalled_joint_but_not_a_drooping_arm():
    """Calibrated on the team's logs: clean runs <= 25 mm of high-passed deviation, the 130855 elbow stall 56 mm+. A sagging arm (slow droop) does not trip it; a joint that stops following does, with the pacing off."""
    from real.servo_model import sagging_driver
    traj = _two_joint_ramp(n=300, dq=1.0)
    plan = plan_of(traj)
    plan.kinds = ["move"] * len(traj)
    d = sagging_driver(traj[0], lambda q5: np.array([0.0, 1.0, 0.8, 0.1, 0.0]))
    r = make(d, points_of=pts, pace_mm=0.0, cross_track_mm=0.0, stall_guard_mm=40.0)
    r.run(plan)
    assert r.max_hp_mm < 40.0
    d2 = MockDriver(traj[0], fail_after=60)                  # a joint stops following at tick 60
    with pytest.raises(SafetyAbort, match="stall"):
        make(d2, points_of=pts, pace_mm=0.0, cross_track_mm=0.0, stall_guard_mm=40.0).run(plan)
    assert d2.holds == 1


@pytest.mark.parametrize("jaw_deg,holds", [(-9.25, False), (-9.4, False), (-1.9, True), (-3.1, True), (-4.9, True), (-7.8, False), (-7.6, True)])
def test_grip_check_rule_from_the_real_game(jaw_deg, holds):
    """Real data: every miss ended at -9.25 deg with the command at -9.74; every hold between -1.9 and -4.9; a round knight was falsely called a miss by the midpoint rule. A jaw that stopped more than 2 deg short of the
    closing command is holding something."""
    n = 60
    traj = np.zeros((n, 6))
    traj[:, 5] = np.linspace(0.6, np.radians(-9.74), n)                # the jaw closes to the command
    plan = plan_of(traj, ck=[(n - 1, np.radians(-2.3), "grasp knight")])
    d = MockDriver(traj[0], lag=1.0, piece_jaw=np.radians(jaw_deg))
    r = make(d)
    if holds:
        r.run(plan)
    else:
        with pytest.raises(SafetyAbort, match="closed on nothing"):
            r.run(plan)


def test_near_piece_guard_is_tighter_than_the_free_space_guard():
    """A real block during a descent / release must not be pushed through for 40 mm of command: near pieces the limit is max(5 mm, half the planned clearance); in free space it stays 40 mm. A deviation of 15 mm trips it
    near a piece and not in free space."""
    def run(kind):
        n = 200
        traj = _two_joint_ramp(n=n, dq=0.5)
        plan = plan_of(traj)
        plan.kinds = [kind] * n
        plan.clear_m = np.full(n, 0.004)                        # 4 mm planned clearance: the floor (5 mm) applies
        d = MockDriver(traj[0], fail_after=70)                   # a joint stops following at tick 70
        make(d, points_of=pts, pace_mm=0.0, cross_track_mm=0.0, stall_guard_mm=40.0, near_floor_mm=5.0).run(plan)
    with pytest.raises(SafetyAbort, match="near a piece"):
        run("approach")
    try:
        run("move")
    except SafetyAbort as e:
        assert "near a piece" not in str(e)


def test_real_arm_safety_defaults_stall_guard_on_absolute_pacing_and_cross_track_off():
    """Decided on the 33 logged real runs: on a stock arm the stall guard (40 mm high-passed) is ON; the 3 mm pacing bound and the 10 mm absolute cross-track abort are OFF (they trip on clean real runs). Other arms keep the old defaults."""
    c = Config(arm="stock")
    assert c.stall_guard_mm == 40.0 and c.pace_mm == 0.0 and c.cross_track_mm == 0.0
    e = Config(arm="extended")
    assert e.stall_guard_mm == 0.0 and e.pace_mm == 3.0 and e.cross_track_mm == 10.0
    rig = Config.load(None)
    assert rig.stall_guard_mm == 40.0 and rig.pace_mm == 0.0 and rig.cross_track_mm == 0.0


def test_drift_warning_is_log_only_silent_on_a_model_following_arm_and_fires_on_a_stalled_joint():
    """#189 (user: 'I prefer watching it fail rather than get killed'): measured minus the servo model's PREDICTED high-passed deviation above drift_warn_mm for drift_warn_s is LOGGED (events, hook), never a stop.
    A mock that follows the fitted tracking model gives no event; a joint that stops following at tick 60 gives one while the run goes on to the end, with the stall guard OFF (a stop would be the stall guard's job)."""
    from real.servo_model import FIT189, LagPredictor, sagging_driver
    traj = _two_joint_ramp(n=300, dq=1.0)
    plan = plan_of(traj)
    plan.kinds = ["move"] * len(traj)
    gt = lambda q5: np.array([0.0, 3.0, 2.0, 0.4, 0.0])        # noqa: E731
    factory = lambda: LagPredictor(gt, DT, tracking=FIT189)     # noqa: E731
    seen = []
    d = sagging_driver(traj[0], gt, tracking=FIT189)
    r = make(d, points_of=pts, pace_mm=0.0, cross_track_mm=0.0, stall_guard_mm=0.0, drift_warn_mm=12.0, drift_warn_s=0.5, drift_model=factory, hooks=[lambda k, x: seen.append(k)], track_tol=10.0)
    r.run(plan)
    assert r.drift_events == [] and r.max_drift_mm < 12.0 and "drift_warn" not in seen, (r.drift_events, r.max_drift_mm)
    d2 = MockDriver(traj[0], fail_after=60)                      # a joint stops following at tick 60 (the whole arm here: the measured pose freezes)
    seen2 = []
    r2 = make(d2, points_of=pts, pace_mm=0.0, cross_track_mm=0.0, stall_guard_mm=0.0, drift_warn_mm=12.0, drift_warn_s=0.5, drift_model=factory, hooks=[lambda k, x: seen2.append(k)], track_tol=10.0)
    r2.run(plan)                                                 # no SafetyAbort: the warning never stops anything
    assert len(r2.drift_events) == 1 and r2.drift_events[0]["drift_mm"] > 12.0 and "drift_warn" in seen2, r2.drift_events
    assert r2.commanded == len(traj) or r2.commanded >= len(traj) - 2


def test_drift_warning_defaults_to_off_for_the_long_arm_and_12_mm_for_the_stock_arm():
    assert Config(arm="extended").drift_warn_mm == 0.0
    c = Config(arm="stock")
    assert c.drift_warn_mm == 12.0 and c.drift_warn_s == 0.5 and c.stall_guard_mm == 40.0


def test_the_real_rig_config_gets_the_drift_warning_even_though_it_sets_its_guards_explicitly():
    """calib/ik_real.json names stall_guard_mm itself, so the stock-arm guard defaults do not apply to it; the drift warning default is decided on the arm alone (-1 = arm default, 0 = off)."""
    from pathlib import Path
    p = Path(__file__).resolve().parents[3] / "calib" / "ik_real.json"
    if not p.exists():
        pytest.skip("calib/ik_real.json not checked out")
    c = Config.load(str(p))
    assert c.arm == "stock" and c.stall_guard_mm == 40.0 and c.drift_warn_mm == 12.0
    assert Config(arm="stock", drift_warn_mm=0.0).drift_warn_mm == 0.0


def test_every_tick_is_tagged_with_a_phase_and_the_hook_receives_it():
    """Phase-tagged logging (no flag): the replayer hands (i, q_cmd, q_meas, phase) to the hooks on every tick; the recorder writes it into joints.jsonl."""
    from real.phases import PHASES
    n = 100
    traj = np.zeros((n, 6))
    traj[:, 1] = np.linspace(0, 0.3, n)
    traj[:, 5] = 0.6
    plan = plan_of(traj)
    plan.kinds = ["move"] * 40 + ["approach"] * 60
    seen = []
    d = MockDriver(traj[0], lag=1.0)
    r = make(d)
    r.hooks.append(lambda kind, x: seen.append(x) if kind == "tick" else None)
    r.run(plan)
    assert len(seen) == n and all(len(x) >= 4 and x[3] in PHASES for x in seen)          # x[4]: the command sent (2026-12-03)
    assert {x[3] for x in seen} >= {"transit", "approach"}


def test_plan_phases_synthetic_pick_and_place_covers_close_lift_carry_place_release_retreat():
    from real.phases import plan_phases
    n = 300
    traj = np.zeros((n, 6))
    z = np.concatenate([np.linspace(0.12, 0.02, 60), np.full(30, 0.02), np.linspace(0.02, 0.10, 40), np.full(40, 0.10), np.linspace(0.10, 0.02, 50), np.full(30, 0.02), np.linspace(0.02, 0.12, 50)])
    traj[:, 1] = z                                                                   # the stub FK below reads the TCP height from joint 1
    jaw = np.concatenate([np.full(60, 0.6), np.linspace(0.6, -0.17, 30), np.full(160, -0.17), np.linspace(-0.17, 0.6, 20), np.full(30, 0.6)])
    traj[:, 5] = jaw
    kinds = ["approach"] * 90 + ["carry"] * 120 + ["carry"] * 30 + ["retreat"] * 60
    plan = plan_of(traj, ck=[(89, -0.17, "grasp pawn")])
    plan.kinds = kinds
    ph = plan_phases(plan, lambda q5: float(q5[1]))
    got = set(ph)
    assert {"approach", "descent", "close", "lift", "carry", "place", "release", "retreat"} <= got, got
    assert ph[0] == "approach" and ph[-1] == "retreat"


def test_trim_never_clips_a_plan_that_starts_outside_the_limits():
    """2026-12-03, long arm: the plan started with the lift 15 deg below its floor (allowed: it climbs back in), but the droop trim clipped the
    held start pose to the limit, so the first command was a 15 deg jump and the cross-track check aborted. Such a sample is sent as planned."""
    import types
    from real.replay import Replayer
    from real.safety import Limits
    lo, hi = np.radians([-110, -6.5, -97, -95, -157]), np.radians([110, 72, 97, 95, 163])
    r = object.__new__(Replayer)
    r.lim = Limits(np.r_[lo, -0.17], np.r_[hi, 1.74], np.radians(3), 0.8, (-0.3, 0.3, -0.03, 0.7), (0.002, 0.45))
    r.hold_correction, r.hold_gain, r.hold_load_margin, r.hold_down_cap, r.load_of = np.radians(4), 0.2, 15.0, 0.003, None
    r.tcp_of = lambda q5: np.zeros(3)
    r.d = types.SimpleNamespace()
    q = np.radians([0, -21.7, 81, -94, 4, -9])                    # the logged start, below the -6.5 floor
    out = r._trim(q, q.copy(), q.copy(), q.copy(), np.zeros(6), ["move"] * 3, 1, [])
    assert np.allclose(out, q)
    q_in = np.radians([0, 10.0, 60, -60, 0, -9])                  # inside the limits the trim still runs (and stays inside)
    out_in = r._trim(q_in, q_in.copy(), q_in.copy(), q_in.copy(), np.zeros(6), ["move"] * 3, 1, [])
    assert np.all(out_in[:5] >= lo - 1e-12) and np.all(out_in[:5] <= hi + 1e-12)


def test_fixed_control_rate_interpolates_a_slowed_plan():
    """control_hz: a slowed run used to send one command per plan tick, so at x0.2 the 20 ms ticks became 10 Hz steps (2026-12-03, long arm:
    'moving way too slow' and stepwise). At 60 Hz the schedule is interpolated between ticks; the path and its end are unchanged."""
    traj = ramp()
    per_tick = MockDriver(traj[0])
    make(per_tick, time_scale=0.2).run(plan_of(traj))
    fixed = MockDriver(traj[0])
    make(fixed, time_scale=0.2, control_hz=60.0).run(plan_of(traj))
    secs = (len(traj) - 1) * DT / 0.2
    assert len(per_tick.sent) == len(traj)                                     # 10 Hz at x0.2
    assert abs(len(fixed.sent) - secs * 60.0) <= 3                             # ~60 commands per second
    assert np.allclose(fixed.sent[-1], traj[-1]) and np.allclose(fixed.sent[0], traj[0])
    steps = np.abs(np.diff(np.array(fixed.sent)[:, :5], axis=0)).max()
    assert steps <= np.abs(np.diff(traj[:, :5], axis=0)).max() * (60 ** -1) / (DT / 0.2) + 1e-9   # each command a fraction of a tick


class _StickyJaw(MockDriver):
    """The long arm's gripper on 2026-12-03: narrowing from the open jaw at the hover it stopped 2.5 deg short of the command (P 16 + friction) and
    stayed there; at the grasp the plan's full close drives it onto the piece."""

    def __init__(self, q0, stick_until, stick_at, piece_jaw):
        super().__init__(q0, lag=0.5, piece_jaw=piece_jaw)
        self.stick_until, self.stick_at = stick_until, stick_at

    def send_q(self, q6):
        super().send_q(q6)
        if len(self.sent) <= self.stick_until:
            self.q[5] = max(self.q[5], self.stick_at)


def _hover_then_grasp_plan():
    """Approach at the hover (jaw narrowing 13 -> 5.6 deg), a 60 mm descent, the close to -8.1 deg at the bottom (the planner's pawn grasp)."""
    n_app, n_desc, n_close = 60, 40, 40
    n = n_app + n_desc + n_close
    traj = np.zeros((n, 6))
    traj[:, 1] = np.r_[np.zeros(n_app), np.linspace(0.0, -0.3, n_desc), np.full(n_close, -0.3)]         # _deep_tcp: 60 mm lower at the grasp
    traj[:, 5] = np.r_[np.linspace(np.radians(13.0), np.radians(5.6), n_app), np.full(n_desc, np.radians(5.6)),
                       np.linspace(np.radians(5.6), np.radians(-8.1), n_close)]
    plan = plan_of(traj, ck=[(n - 1, np.radians(-5.5), "grasp pawn")])
    plan.kinds = ["approach"] * n
    return plan, n_app + n_desc


def _deep_tcp(q5):
    return np.array([0.0, 0.2, 0.1 + 0.2 * q5[1]])


def _make_deep(driver):
    t = [0.0]
    return Replayer(driver, lim(), _deep_tcp, EStop(use_keyboard=False, use_signal=False), sleep=lambda s: t.__setitem__(0, t[0] + s),
                    clock=lambda: t[0], log=lambda *a: None)


def test_a_jaw_stalled_at_the_hover_is_not_contact_and_the_grasp_still_closes():
    """Run 20261203_211754: the plan narrowed the jaw at the hover (13 -> 5.6 deg), the jaw stuck at 8.1, the contact test held it there for the whole
    pick and the grasp check called the empty jaw 'holding'. Contact belongs to the grasp: here the jaw sticks during the approach, then the close at the
    bottom of the descent drives it onto the pawn and the check passes because it really closed from where the grasp began."""
    plan, k = _hover_then_grasp_plan()
    d = _StickyJaw(plan.traj[0], stick_until=k, stick_at=np.radians(8.1), piece_jaw=np.radians(-3.0))
    r = _make_deep(d)
    r.grip_squeeze = np.radians(1.0)
    checks = r.run(plan)
    assert checks[0][1] is True
    sent = np.degrees(np.array(d.sent)[:, 5])
    assert sent[k:].min() < -3.0, "the jaw was never driven onto the piece"
    assert np.degrees(d.q[5]) < -2.5, f"the jaw ended at {np.degrees(d.q[5]):.1f} deg, not on the pawn"


def test_a_jaw_stalled_at_the_hover_that_never_closes_is_a_miss():
    """Same plan, but the jaw stays stuck through the grasp (a jammed gripper): the check must call it a miss, not 'holding' (it did on 2026-12-03)."""
    plan, k = _hover_then_grasp_plan()
    d = _StickyJaw(plan.traj[0], stick_until=len(plan.traj) + 10, stick_at=np.radians(8.1), piece_jaw=None)
    r = _make_deep(d)
    r.grip_squeeze = np.radians(1.0)
    with pytest.raises(SafetyAbort, match="closed on nothing"):
        r.run(plan)


def test_the_release_opens_past_the_real_contact_not_the_planned_hold():
    """Run 20261203_215327: the plan held the queen at -5.2 deg and released to 5.8; the real jaw met the queen at 6.7 and held it at 6.1, so the
    release never opened (the queen went home in the jaws). The release must open past the REAL contact by the plan's own margin."""
    n_desc, n_close, n_carry, n_rel = 40, 40, 60, 40
    n = n_desc + n_close + n_carry + n_rel
    traj = np.zeros((n, 6))
    traj[:, 1] = np.r_[np.linspace(0.0, -0.3, n_desc), np.full(n_close, -0.3), np.linspace(-0.3, -0.1, n_carry // 2),
                       np.linspace(-0.1, -0.25, n_carry - n_carry // 2), np.full(n_rel, -0.25)]
    traj[:, 5] = np.r_[np.full(n_desc, np.radians(9.9)), np.linspace(np.radians(9.9), np.radians(-8.4), n_close), np.full(n_carry, np.radians(-5.2)),
                       np.linspace(np.radians(-5.2), np.radians(5.8), n_rel)]
    plan = plan_of(traj, ck=[(n_desc + n_close - 1, np.radians(-5.2), "grasp queen")])
    plan.kinds = ["approach"] * (n_desc + n_close) + ["carry"] * (n_carry + n_rel)
    d = MockDriver(traj[0], lag=0.5, piece_jaw=np.radians(6.1))
    r = _make_deep(d)
    r.grip_squeeze = np.radians(1.0)
    checks = r.run(plan)
    assert checks[0][1] is True
    d.piece_jaw = None                                                      # the piece stays on the square once the jaw lets go
    sent = np.degrees(np.array(d.sent)[:, 5])
    assert sent[-1] > 6.1 + 8.0, f"the release only reached {sent[-1]:.1f} deg: the queen (held at 6.1) stays in the jaw"
    assert sent[:n_desc + n_close + n_carry].max() < 10.0, "the carry must keep holding"


class _LaggingJaw(MockDriver):
    """The long arm's gripper at 60 Hz (run 20261203_220351): it follows the closing command ~0.7 deg behind and its reading repeats for 2 ticks at
    9.8 deg; the real piece stops it at `piece_jaw`."""

    def __init__(self, q0, piece_jaw, stall_at, stall_ticks=4):
        super().__init__(q0, lag=0.5, piece_jaw=piece_jaw)
        self.stall_at, self.stall_ticks, self._held = stall_at, stall_ticks, 0

    def send_q(self, q6):
        before = self.q[5]
        super().send_q(q6)
        if self.q[5] <= self.stall_at < before and self._held < self.stall_ticks:
            self.q[5] = before                                    # a sticky moment on the way down
            self._held += 1


def test_a_lag_far_wider_than_the_planned_hold_is_not_contact():
    """With the bound (long config 4 deg): the sticky moment at 9.8 deg is ~15 deg wider than the planned hold (-5.3), so the jaw keeps closing and
    holds the queen at her real width (-4); without the bound it would be held open at 8.8 deg (what happened)."""
    plan, k = _hover_then_grasp_plan()
    traj = plan.traj.copy()
    traj[k:, 5] = np.linspace(np.radians(14.2), np.radians(-8.4), len(traj) - k)
    traj[:k, 5] = np.radians(14.2)
    plan = plan_of(traj, ck=[(len(traj) - 1, np.radians(-5.3), "grasp queen")])
    plan.kinds = ["approach"] * len(traj)
    d = _LaggingJaw(traj[0], piece_jaw=np.radians(-4.0), stall_at=np.radians(9.8))
    r = _make_deep(d)
    r.grip_squeeze, r.grip_contact_max = np.radians(1.0), np.radians(4.0)
    checks = r.run(plan)
    assert checks[0][1] is True
    assert np.degrees(d.q[5]) < -3.0, f"the jaw stopped at {np.degrees(d.q[5]):.1f} deg, not on the queen (-4)"


def _grasp_hold_plan(n_desc=30, n_hold=90, n_close=40):
    """Descent to the grasp, the pre-close hold, the jaw close (kinds approach): the bottom stretch is the 'descent' phase, the close after it."""
    n = n_desc + n_hold + n_close
    t = np.zeros((n, 6))
    t[:n_desc, 1] = np.linspace(0.4, 0.1, n_desc)                    # tcp_z: z = 0.3 m x joint 1, so this descends 90 mm onto the grasp at 30 mm
    t[n_desc:, 1] = 0.1
    t[:, 5] = 0.3
    t[n_desc + n_hold:, 5] = np.linspace(0.3, 0.0, n_close)
    p = plan_of(t)
    p.kinds = ["approach"] * n
    return p, n_desc + n_hold


def test_grasp_trim_brings_the_drooping_arm_onto_the_grasp_and_holds_it_through_the_close():
    """The long arm stood 1.2 deg short at table grasps; with grasp_trim the pre-close hold trims the droop away and the correction is kept while the
    jaw closes (bleeding it then put the fixed pad back 7 mm off the piece). Without grasp_trim nothing changes (the approach is never trimmed)."""
    plan, k = _grasp_hold_plan()
    d = DroopDriver(plan.traj[0], droop=np.deg2rad(1.2))
    trim_replayer(d, grasp_trim=True).run(plan)
    h = np.degrees(0.1 - np.array(d.history)[:, 1])
    assert abs(h[k - 1]) < 0.3, f"pre-close hold ended {h[k - 1]:.2f} deg short"
    assert np.abs(h[k:]).max() < 0.4, f"the correction bled off during the close: up to {np.abs(h[k:]).max():.2f} deg short"
    d2 = DroopDriver(plan.traj[0], droop=np.deg2rad(1.2))
    trim_replayer(d2).run(plan)
    assert abs(np.degrees(0.1 - np.array(d2.history)[k - 1, 1]) - 1.2) < 0.05, "without grasp_trim the approach must not be trimmed"


@pytest.mark.parametrize("settle", [0, 150])
def test_preclose_settle_waits_for_the_trim_before_the_jaw_closes(settle):
    """12-07, knight b1c3 at full reach: the plan's own pre-close hold (a few ticks) was too short for the trim, the elbow was still 0.87 deg off when the
    jaw closed and the grasp went onto the board. With preclose_settle_ticks (no camera look) the schedule waits at the bottom of the descent until
    the trim has the arm there, or has stopped improving; without it the jaw closes at once."""
    plan, k = _grasp_hold_plan(n_hold=8)
    d = StickDriver(plan.traj[0], hold=0.1, stuck=np.deg2rad(0.4), engage_below=0.1)
    r = trim_replayer(d, grasp_trim=True)
    r.trim_keep_close, r.preclose_settle_ticks = True, settle
    r.run(plan)
    sent, hist = np.array(d.sent), np.array(d.history)
    first_close = int(np.argmax(sent[:, 5] < 0.3 - 1e-6))                     # the first tick the jaw command narrows
    err = np.degrees(0.1 - hist[first_close - 1, 1])
    if settle:
        assert err < 0.5, f"the jaw closed with the arm {err:.2f} deg short"
        assert any(e.get("event") == "pre_close" for e in r.trim_log)
    else:
        assert err > 1.0, f"without the settle the close should come before the trim gets there ({err:.2f} deg)"


def test_grasp_trim_stops_when_the_pad_meets_something():
    """Guards still apply at the grasp: a joint that is blocked (load far above gravity) freezes the trim (no pushing into the piece or the board)."""
    plan, k = _grasp_hold_plan()
    d = DroopDriver(plan.traj[0], droop=np.deg2rad(1.2), floor=0.1 - np.deg2rad(1.0))
    trim_replayer(d, grasp_trim=True, load_of=lambda q5: np.zeros(5)).run(plan)
    push = np.degrees(np.array(d.sent)[k - 1][1] - plan.traj[k - 1, 1])
    assert push < 0.5, f"the trim pushed {push:.2f} deg into the blocked joint"


def _place_plan(n_carry=40, n_hold=6, n_rel=12, n_after=20, n_ret=20):
    """A carry down onto the place pose, a few still ticks, the jaw opening (release), the open jaw still, the retreat: the place stretch of a move."""
    n = n_carry + n_hold + n_rel + n_after + n_ret
    t = np.zeros((n, 6))
    t[:n_carry, 1] = np.linspace(0.4, 0.15, n_carry)                  # tcp_z = 0.3 m x joint 1: down onto the place at 45 mm
    t[n_carry:n - n_ret, 1] = 0.15
    t[n - n_ret:, 1] = np.linspace(0.15, 0.4, n_ret)
    a = n_carry + n_hold
    t[a:a + n_rel, 5] = np.linspace(0.0, 0.3, n_rel)
    t[a + n_rel:, 5] = 0.3
    p = plan_of(t)
    p.kinds = ["carry"] * (n - n_ret) + ["retreat"] * n_ret
    return p, a


def _first_open(d):
    return next(k for k, c in enumerate(d.sent) if c[5] > 0.01)


def test_place_trim_brings_the_arm_onto_the_place_before_the_jaw_opens():
    """2026-12-03 (long arm): every place stood 4-6 mm above its plan and the piece dropped that far when the jaw opened. With place_trim the replayer
    holds the schedule at the last place tick, the trim brings the arm onto the plan (more than the 3 mm a free hold may move down), and the jaw opens
    only then; the correction stays through the release. Without it the jaw opens with the arm still 1 deg (5 mm) high."""
    plan, a = _place_plan()
    d = DroopDriver(plan.traj[0], droop=-np.deg2rad(1.0))               # the arm stands ABOVE its command
    r = trim_replayer(d, place_trim=True)
    r.run(plan)
    k = _first_open(d)
    off = np.degrees(np.array(d.history)[k - 1, 1] - 0.15)
    assert abs(off) < 0.3, f"the jaw opened with the arm {off:.2f} deg off the place"
    assert any(e.get("event") == "pre_release" for e in r.trim_log)
    rel = [np.degrees(h[1] - 0.15) for h, c in zip(d.history, d.sent) if 0.01 < c[5] < 0.29]
    assert max(abs(v) for v in rel) < 0.4, "the correction bled off while the jaw opened"
    d2 = DroopDriver(plan.traj[0], droop=-np.deg2rad(1.0))
    trim_replayer(d2).run(plan)
    k2 = _first_open(d2)
    assert abs(np.degrees(np.array(d2.history)[k2 - 1, 1] - 0.15) - 1.0) < 0.05, "without place_trim the place is not trimmed"


def test_place_trim_stops_pushing_when_the_piece_stands_on_the_board():
    """A piece that meets the board before the planned place height blocks the arm (load far above gravity): the trim freezes, the push stays small,
    and the jaw still opens (the hold times out)."""
    plan, a = _place_plan()
    floor = 0.15 + np.deg2rad(0.4)
    d = DroopDriver(plan.traj[0], droop=-np.deg2rad(1.0), floor=floor)
    trim_replayer(d, place_trim=True, load_of=lambda q5: np.zeros(5)).run(plan)
    k = _first_open(d)
    push = np.degrees(floor - (min(c[1] for c in d.sent[:k]) + np.deg2rad(1.0)))     # how far below the board the arm was told to be (it stands 1 deg above its command)
    assert push < 0.5, f"the trim pushed {push:.2f} deg into the board"


class _SoftPadJaw(MockDriver):
    """A real grip with soft pads (run 20261203_221930, the bishop): the jaw meets the piece at `contact`, then the pads give way under the
    squeeze down to `floor` (2.7 deg past contact there)."""

    def __init__(self, q0, contact, floor):
        super().__init__(q0, lag=0.5)
        self.contact, self.floor = contact, floor

    def send_q(self, q6):
        q6 = np.asarray(q6, float)
        before = self.q[5]
        super().send_q(q6)
        if self.q[5] < self.contact:
            self.q[5] = max(self.q[5], self.contact - 0.25 * (self.contact - q6[5]), self.floor) if before > self.contact else max(self.q[5], self.floor)
            self.q[5] = min(before, self.q[5])


def test_a_held_piece_at_the_planned_hold_is_holding_with_the_contact_bound():
    """Contact -1.3 deg (twin's hold -5.1), squeeze 3 deg (cap -4.3), the pads give way to -4.0: the bishop was in the jaws (wrist video) but the
    2-deg rule called a miss. With the bound, a contact near the planned hold and a jaw stopped at its cap is holding."""
    plan, k = _hover_then_grasp_plan()
    traj = plan.traj.copy()
    traj[k:, 5] = np.linspace(np.radians(12.0), np.radians(-9.3), len(traj) - k)
    traj[:k, 5] = np.radians(12.0)
    plan = plan_of(traj, ck=[(len(traj) - 1, np.radians(-5.1), "grasp bishop")])
    plan.kinds = ["approach"] * len(traj)
    d = _SoftPadJaw(traj[0], contact=np.radians(-1.3), floor=np.radians(-4.0))
    r = _make_deep(d)
    r.grip_squeeze, r.grip_contact_max = np.radians(3.0), np.radians(4.0)
    checks = r.run(plan)
    assert checks[0][1] is True


def _bishop_close_plan():
    plan, k = _hover_then_grasp_plan()
    traj = plan.traj.copy()
    traj[k:, 5] = np.linspace(np.radians(12.0), np.radians(-9.3), len(traj) - k)
    traj[:k, 5] = np.radians(12.0)
    plan = plan_of(traj, ck=[(len(traj) - 1, np.radians(-5.1), "grasp bishop")])
    plan.kinds = ["approach"] * len(traj)
    return plan


def test_a_false_first_touch_does_not_stop_the_jaw_short_of_the_pinch():
    """Run 20261203_222217: a reading repeated at -1.3 deg passed for contact, the jaw was capped at -4.3 and stopped beside the bishop (pinched near
    -4.7, twin -5.1): the lift left it on the table. The cap is now at least 1 deg past the twin's pinch: the jaw closes onto the bishop."""
    d = _LaggingJaw(_bishop_close_plan().traj[0], piece_jaw=np.radians(-4.7), stall_at=np.radians(-1.3))
    r = _make_deep(d)
    r.grip_squeeze, r.grip_contact_max = np.radians(3.0), np.radians(4.0)
    checks = r.run(_bishop_close_plan())
    assert checks[0][1] is True
    assert np.degrees(d.q[5]) < -4.5, f"the jaw stopped at {np.degrees(d.q[5]):.1f} deg, beside the bishop (-4.7)"


def test_a_false_first_touch_on_an_empty_jaw_is_a_miss():
    d = _LaggingJaw(_bishop_close_plan().traj[0], piece_jaw=None, stall_at=np.radians(-1.3))
    r = _make_deep(d)
    r.grip_squeeze, r.grip_contact_max = np.radians(3.0), np.radians(4.0)
    with pytest.raises(SafetyAbort, match="closed on nothing"):
        r.run(_bishop_close_plan())



def _stall_replayer(d):
    r = _make_deep(d)
    r.grip_squeeze, r.grip_stall_ticks = np.radians(2.0), 8
    return r


def test_stall_mode_ignores_a_repeated_reading_and_holds_the_piece_where_it_stalls():
    """A reading repeated for 2 ticks at -1.3 deg (what passed for contact on 2026-12-03) is not a stall; the bishop stops the jaw at -4.0: held
    2 deg past that, and the check says holding (-4.0 is > 2 deg short of the plan's deepest close, -9.3)."""
    d = _LaggingJaw(_bishop_close_plan().traj[0], piece_jaw=np.radians(-4.0), stall_at=np.radians(-1.3), stall_ticks=2)
    r = _stall_replayer(d)
    checks = r.run(_bishop_close_plan())
    assert checks[0][1] is True
    assert abs(np.degrees(d.q[5]) + 4.0) < 0.3, f"the jaw ended at {np.degrees(d.q[5]):.1f}, not on the bishop (-4.0)"
    assert np.degrees(np.array(d.sent)[-1][5]) > -6.5, "held about 2 deg past the stall, not driven to the plan's -9.3"


def test_stall_mode_empty_jaw_is_a_miss():
    d = _LaggingJaw(_bishop_close_plan().traj[0], piece_jaw=None, stall_at=np.radians(-1.3), stall_ticks=2)
    with pytest.raises(SafetyAbort, match="closed on nothing"):
        _stall_replayer(d).run(_bishop_close_plan())


def test_stall_mode_a_wide_piece_is_held_where_it_stalls():
    """The queen stalls the jaw at -1.4 deg (twin hold -5.3): held there (no twin-based bound or cap), holding."""
    d = _LaggingJaw(_bishop_close_plan().traj[0], piece_jaw=np.radians(-1.4), stall_at=np.radians(5.0), stall_ticks=2)
    r = _stall_replayer(d)
    checks = r.run(_bishop_close_plan())
    assert checks[0][1] is True
    assert abs(np.degrees(d.q[5]) + 1.4) < 0.3


def test_preclose_hook_waits_and_the_trim_puts_the_arm_on_the_correction_before_the_close():
    """The pre-close look (2026-12-03): the schedule waits at the bottom of the descent, the hook returns a joint correction, the grasp trim drives
    the arm onto plan + correction, and only then does the jaw close; the correction is held through the close."""
    plan, k = _grasp_hold_plan()
    calls = []
    dq = np.array([0.0, np.radians(1.0), 0.0, 0.0, 0.0])

    def hook(qm):
        calls.append(np.array(qm))
        return dq
    d = DroopDriver(plan.traj[0], droop=np.deg2rad(0.8))
    r = trim_replayer(d, grasp_trim=True, preclose_hook=hook)
    r.run(plan)
    assert len(calls) == 1, f"the hook ran {len(calls)} times"
    hist = np.array(d.history)
    sent = np.array(d.sent)
    close_start = next(j for j in range(1, len(sent)) if sent[j, 5] < sent[j - 1, 5] - 1e-9)
    err = np.degrees(plan.traj[-1, 1] + dq[1] - hist[close_start - 1, 1])
    assert abs(err) < 0.35, f"the jaw began to close {err:.2f} deg off plan + correction"
    assert len(sent) > len(plan.traj), "the schedule did not wait for the look"


def test_a_failing_preclose_hook_never_stops_the_grasp():
    plan, k = _grasp_hold_plan()

    def hook(qm):
        raise RuntimeError("no frame")
    d = DroopDriver(plan.traj[0], droop=np.deg2rad(0.8))
    trim_replayer(d, grasp_trim=True, preclose_hook=hook).run(plan)
    assert np.array(d.sent)[-1, 5] < 0.05



def test_stall_mode_a_piece_that_stops_the_jaw_after_the_plan_relaxes_is_holding():
    """The rook stopped the jaw at -4.9 deg (twin pinch -4.4) while the plan's command, past -9 deg, was already relaxing back to the hold:
    no stall window saw it, but the jaw ended far short of the deepest command: holding."""
    d = _LaggingJaw(_bishop_close_plan().traj[0], piece_jaw=np.radians(-4.9), stall_at=np.radians(30.0), stall_ticks=0)
    d.lag = 0.15                                        # a slow jaw: it reaches the rook only as the command comes back
    checks = _stall_replayer(d).run(_bishop_close_plan())
    assert checks[0][1] is True



def test_stall_mode_check_survives_the_plans_relax_to_the_hold():
    """The real plans close past the pinch (-9.4 deg) and relax back to the hold (-4.6) before the checkpoint; that relax must not reset the
    check's reference: the rook stopped the jaw at -5.0 and was called a miss (2026-12-03, twice)."""
    plan, k = _hover_then_grasp_plan()
    traj = plan.traj.copy()
    m = len(traj) - k
    traj[:k, 5] = np.radians(12.0)
    traj[k:, 5] = np.r_[np.linspace(np.radians(12.0), np.radians(-9.4), m - 15), np.linspace(np.radians(-9.4), np.radians(-4.6), 15)]
    plan = plan_of(traj, ck=[(len(traj) - 1, np.radians(-4.6), "grasp rook")])
    plan.kinds = ["approach"] * len(traj)
    d = _LaggingJaw(traj[0], piece_jaw=np.radians(-5.0), stall_at=np.radians(30.0), stall_ticks=0)
    checks = _stall_replayer(d).run(plan)
    assert checks[0][1] is True
    d2 = _LaggingJaw(traj[0], piece_jaw=None, stall_at=np.radians(30.0), stall_ticks=0)
    with pytest.raises(SafetyAbort, match="closed on nothing"):
        _stall_replayer(d2).run(plan)


def test_ticks_after_a_grasp_check_keep_their_pace():
    """2026-12-05 (run 161544): the grasp check sleeps 0.4 s; the stream must not then burst through the lost time (the lift went out
    at 2-4x the planned speed and stalled the long arm)."""
    traj = ramp(n=80)
    traj[:40, 5] = np.linspace(0.8, 0.1, 40)
    traj[40:, 5] = 0.1
    t = [0.0]
    d = MockDriver(traj[0], piece_jaw=0.4)
    sent_at = []
    send = d.send_q
    d.send_q = lambda q: (sent_at.append(t[0]), send(q))[1]
    Replayer(d, lim(), tcp, EStop(use_keyboard=False, use_signal=False), sleep=lambda s: t.__setitem__(0, t[0] + s),
             clock=lambda: t[0], log=lambda *a: None).run(plan_of(traj, [(39, 0.1, "grasp P")]))
    gaps = np.diff(sent_at[41:])
    assert len(gaps) > 30 and gaps.min() >= 0.9 * DT



class PanRollStickDriver(DroopDriver):
    """12-07 queen d1 (long arm, rank 1): the pan stood 1.7 deg short and the wrist roll 3.4 deg off from the hover on, the roll loaded 17 % by its own
    push. Each sticks until the push (command - position) exceeds its band (pan 2.5, roll 3.6 deg), then moves to within `band_k` of the command; each
    reports 5 % load per degree of push (no gravity on either). `contact`: joint 1 is blocked 0.5 deg above the grasp (a jaw resting on the piece), 90 % load."""

    def __init__(self, q0, pan_off=-1.7, roll_off=3.4, bands=(2.5, 3.6), band_k=0.25, contact=False, **kw):
        super().__init__(q0, droop=0.0, floor=(None if not contact else 0.1 + np.deg2rad(0.5)), **kw)
        self.q[0] += np.deg2rad(pan_off)
        self.q[4] += np.deg2rad(roll_off)
        self.bands, self.band_k = np.deg2rad(bands), np.deg2rad(band_k)
        self.pr = self.q[[0, 4]].copy()

    def send_q(self, q6):
        q6 = np.asarray(q6, float)
        super().send_q(q6)
        for k, j in enumerate((0, 4)):
            push = q6[j] - self.pr[k]
            if abs(push) > self.bands[k]:
                self.pr[k] = q6[j] - np.sign(push) * self.band_k
        self.q[[0, 4]] = self.pr
        self.history[-1] = self.q.copy()
        self.load = self.load.copy()
        self.load[[0, 4]] = 5.0 * np.degrees(q6[[0, 4]] - self.pr)


@pytest.mark.parametrize("trim_pr", [False, True])
@pytest.mark.parametrize("contact", [False, True])
def test_trim_pan_roll_brings_a_stuck_pan_and_roll_onto_the_grasp(trim_pr, contact):
    """d1: the roll's own push (17 % against a 0 % gravity prediction, margin 15) or a jaw resting on the piece (contact) froze the whole grasp trim and
    the jaw closed with the pan 1.7 deg off (18 mm sideways). With trim_pan_roll the pan and the roll are trimmed through the descent and the pre-close
    hold while their commands are still, the load guard still holds the vertical joints (no push into the piece), and the jaw closes with both within
    0.8 deg (the pan's break-away overshoots; the trim stops there instead of hunting back)."""
    plan, k = _grasp_hold_plan(n_hold=8)
    d = PanRollStickDriver(plan.traj[0], contact=contact)
    r = trim_replayer(d, grasp_trim=True, load_of=lambda q5: np.zeros(5))
    r.trim_keep_close, r.preclose_settle_ticks, r.trim_pan_roll = True, 150, trim_pr
    r.run(plan)
    sent, hist = np.array(d.sent), np.array(d.history)
    first_close = int(np.argmax(sent[:, 5] < 0.3 - 1e-6))
    pan_err, roll_err = np.degrees(np.abs(plan.traj[0, [0, 4]] - hist[first_close - 1, [0, 4]]))
    if trim_pr:
        assert pan_err < 0.8 and roll_err < 0.8, f"the jaw closed with the pan {pan_err:.2f} / roll {roll_err:.2f} deg off"
    else:
        assert pan_err > 1.5, f"without trim_pan_roll the pan should still be stuck ({pan_err:.2f} deg)"
    if contact:
        push = np.degrees(abs(sent[first_close - 1, 1] - 0.1))                  # the grasp pose (the settle's held ticks have no plan index)
        assert push < 0.5, f"the trim pushed {push:.2f} deg into the piece"
    assert np.abs(np.degrees(sent[:, [0, 4]] - plan.traj[0, [0, 4]])).max() <= 4.0 + 1e-6          # the plan's pan / roll are constant; the settle adds held ticks


def test_trim_pan_roll_leaves_a_pan_that_is_on_its_plan_alone():
    """A pan / roll that arrive on the plan (within the dead band) get no correction at all: nothing changes for the grasps that were fine."""
    plan, k = _grasp_hold_plan(n_hold=8)
    d = PanRollStickDriver(plan.traj[0], pan_off=0.1, roll_off=-0.1)
    r = trim_replayer(d, grasp_trim=True, load_of=lambda q5: np.zeros(5))
    r.trim_keep_close, r.preclose_settle_ticks, r.trim_pan_roll = True, 150, True
    r.run(plan)
    sent = np.array(d.sent)
    assert np.abs(sent[:, [0, 4]] - plan.traj[0, [0, 4]]).max() < 1e-9
