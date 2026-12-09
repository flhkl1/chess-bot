"""#597: the fast mover must grasp on the long arm. Harness = the real Replayer (trim, pre-close settle, guards) on a fast pick-and-place plan built by
fastmove's own row builders, driven by a servo plant with the rig's behaviour that the 12-07 / 12-08 rig logs show (docs/NIGHT_20261207.md, PR #557):
  * LeRobot's goal clamp (max_relative_target 6 deg): the goal never leads the present position by more than that;
  * the servo's P-term load (P32: ~10.5 % of max per deg of error) against gravity, and static friction in load units: a joint moves only when the
    servo's torque beats gravity plus the friction, so an arm that arrives behind stays behind (g1: the elbow 4.6 deg off, load 35-44 %);
  * a joint speed it really tracks (VTRACK) under the clamp, below the plan's 20 deg/s.
No MuJoCo (the fake twin of test_fastmove: joint 1 is the height). The real e7e5 numbers (pre_close err_deg, close-tick lag) are asked on #439;
if they show a settled arm with the jaw beside the pawn, the cause is aim, not this."""
import numpy as np
import pytest

from real import fastmove as FM
from real.driver import MockDriver
from real.phases import plan_phases
from real.tests.test_fastmove import G_OPEN, G_PIECE, _fast_plan, _first_close, _q
from real.tests.test_safety_replay import tcp_z, trim_replayer

import types

DT = FM.DT
KPD = 10.5            # % of max load per deg of servo error at P32 (P16: ~5.3 %/deg, servo_model.py)
GRAV = -20.0          # % load of gravity on joint 1 at the grasp pose (the servo must push AGAINST it going down: the stuck side)
STICK = 24.0          # % load of static friction on top of gravity: stuck at (24 + 20) / 10.5 = 4.2 deg, load 44 % (g1: the elbow 4.2 deg off at 35-44 %)
VTRACK = np.radians(45.0)     # rad/s the joint follows at the clamp (the rig's caps are 50-60 deg/s; the plan runs at 0.97 of them)
PLAN_DPS = 60.0
CLAMP = np.radians(6.0)


@pytest.fixture(autouse=True)
def _rig_speeds():
    FM.set_speeds(types.SimpleNamespace(joint_speed_dps=[PLAN_DPS] * 5))
    yield
    FM.set_speeds(None)


class ClampedServo(MockDriver):
    """Five joints, each: goal = present + clip(command - present, +-clamp); load = KPD * (goal - present); moves toward the goal only when the load
    beats gravity (joint 1) + static friction, at most VTRACK. The jaw is ideal and stops at G_PIECE (a piece)."""

    def __init__(self, q0):
        super().__init__(q0, lag=1.0)
        self.q = np.asarray(q0, float).copy()
        self.grav = np.zeros(6)
        self.grav[1] = GRAV
        self.load = np.zeros(6)
        self.history, self.leads = [], []

    def send_q(self, q6):
        q6 = np.asarray(q6, float)
        self.sent.append(q6.copy())
        q = self.q.copy()
        lead = q6[:5] - q[:5]
        self.leads.append(lead.copy())
        e = np.degrees(np.clip(lead, -CLAMP, CLAMP))              # deg, the clamped goal minus present
        net = KPD * e - self.grav[:5] * (e != 0)          # load beyond what gravity needs (gravity pulls joint 1 down: the P-load must beat it)
        move = np.abs(net) > STICK
        dq = np.radians((np.abs(net) - STICK) / KPD)       # deg of error beyond the friction band
        q[:5] += np.where(move, np.sign(net) * np.minimum(dq, VTRACK * DT), 0.0)
        q[5] = q6[5]
        q[5] = max(q[5], G_PIECE)
        self.load = np.r_[KPD * e, 0.0]
        self.q = q
        self.history.append(q.copy())

    def read_load(self):
        return self.load


def _run(flags, q_s=None):
    q_s = np.r_[_q(0.6), G_OPEN] if q_s is None else q_s
    FM.COLUMN_DPS = 10.0 if flags else 0.0
    try:
        plan = _fast_plan(q_s)
    finally:
        FM.COLUMN_DPS = 0.0
    d = ClampedServo(plan.traj[0])
    r = trim_replayer(d, grasp_trim=True, hold_down_cap=0.05, load_of=lambda q5: np.array([0.0, GRAV, 0.0, 0.0, 0.0]))
    r.trim_keep_close, r.preclose_settle_ticks, r.free_hold_window = True, 150, 60
    if flags:
        r.hover_settle_ticks, r.trim_load_per_deg = 150, KPD
    try:
        r.run(plan)
    except Exception as e:           # noqa: BLE001  (an abort is a result here, read from the history)
        r.err = e
    k = _first_close(d.sent)
    err = float(np.degrees(0.1 - np.array(d.history)[k - 1, 1])) if k else float("nan")
    return plan, d, r, k, err


def test_red_the_elbow_stays_behind_at_the_close_without_the_gates():
    """The 12-07 g1 mechanism on the harness: the arm arrives behind, the trim's load guard reads the servo's own P-load as contact and does not
    integrate, so the jaw closes with the joint more than 1 deg off the plan."""
    plan, d, r, k, err = _run(False)
    assert k, "the jaw never closed"
    assert abs(err) > 1.0, f"expected the RED (arm {err:.2f} deg off at the close); the harness no longer reproduces the miss"


def test_green_the_gates_bring_the_arm_onto_the_grasp_before_the_close():
    plan, d, r, k, err = _run(True)
    assert k and abs(err) < 1.0, f"the jaw closed with the arm {err:.2f} deg off the grasp"
    ev = [e for e in r.trim_log if e.get("event") == "hover_gate"]
    assert ev and ev[0]["hold_ticks"] > 20 and ev[0]["err_deg"] < 1.0, f"the hover gate did not wait for the arm / bring it in: {ev}"
    # NOT claimed: the toy plant's stick-slip leaves 0.8 deg (the gate logs settled=False and goes on); the rig's own numbers decide the thresholds


def test_green_the_column_is_slow_enough_to_track_under_the_clamp():
    """With the slow column the joint's goal never leads by the clamp while it goes down: the executed path is the planned one."""
    plan, d, r, k, err = _run(True)
    ph = plan_phases(plan, lambda q5: float(tcp_z(q5)[2]))
    desc = [i for i, p in enumerate(ph) if p in ("descent",)]
    lead = np.degrees(np.abs(np.array(d.leads)[desc, 1]))
    assert lead.max() < 6.0, f"the elbow's goal led by {lead.max():.1f} deg (the clamp) during the descent"
