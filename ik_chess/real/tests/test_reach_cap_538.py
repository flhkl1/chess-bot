"""#538: the real long arm's runner aborted three times in two nights with "stall: the arm is 40-41 mm off its expected pose beyond the slow droop (limit 40 mm)", always on a fast hover to a far square: the pan lags
5.5 deg, which is 40 mm at that reach, and the per-joint speed caps (rad/s) know nothing of the lever arm. `Session.reach_capped` (timing.stall_scale) predicts the replayer's own stall metric for the plan it is about to
send and slows the replay until the prediction is under cfg.stall_margin x the limit. The 40 mm limit is unchanged.

  * the three real aborts (runner logs 20261206_234426 hover a5, 20261206_235607 carry to d4, 20261207_022429 c6-f6, rows up to the abort in data/stall538_logs.json) are reproduced from cmd / meas, and the cap
    brings the PREDICTED peak of the same command stream under the limit;
  * paired sim test (#551): a plant whose servo lags 25 % more than the fitted model (the model under-predicts the logged stalls by up to 6 mm: its worst case) driven through Session.execute with the logged c6-f6 command
    stream (the real abort, run 20261207_022429; the stream does not depend on the Twin's planner) peaks at 47.7 mm without the cap (>= 45 mm asserted: 5 mm over the limit), aborts with "stall" when the cap is off
    (stall_margin = 0) and completes under the 40 mm limit with the default. The same plant through a fresh hover to a5 peaks at 39.6-40.1 mm uncapped, a coin flip around the limit: on main the hover also ran a go-home
    round trip first (Session.go_ready), which the long-arm branch dropped (arm already at the ready pose), and that moved the peak; the hover is kept as a cap-on test only;
  * a slow plan is left alone.
Run from ik_chess/: python -m pytest real/tests/test_reach_cap_538.py -q"""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import dataclasses
import json
import math
from pathlib import Path

import chess
import numpy as np
import pytest

from real.boardlayout import load_model
from real.config import Config
from real.driver import MockDriver
from real.safety import EStop, SafetyAbort
from real.servo_model import FIT_LONG_538, TrackingState, stall_servo_params
from real.session import DRY, FULL, Session
from real.timing import predicted_stall_peak, stall_scale
from real.twin import Plan

DATA = Path(__file__).parent / "data"
LOGS = json.loads((DATA / "stall538_logs.json").read_text())
HZ = 60.0
from real.tests.rig42_setup import WOODEN      # noqa: E402

RIG = dict(arm="long", setup=dict(WOODEN), stall_guard_mm=40.0, pace_mm=0.0, cross_track_mm=0.0, joint_speed_dps=(60.0, 50.0, 50.0, 60.0, 50.0), max_speed_rad_s=1.6,       # Jack's rig (calib/ik_real_long.json on jack/long-arm-bringup)
           workspace_xy_m=(-0.4, 0.4, -0.03, 0.7), workspace_z_m=(0.002, 0.45), shoulder_lift_max_deg=75.0, joint_margin_deg=0.5, planner_margin_deg=2.5)
BOARD = {"pre_ruler": "board_model_rig42.json", "ruler": "board_model_rig42_ruler.json"}      # the 42 mm rig board before / after the 12-07 02:09 ruler correction (top 33.8 -> 57.5 mm)
WORST_CASE = 1.25                                                                              # the plant's velocity lag vs the fitted model (see the module docstring)


@pytest.fixture(scope="module")
def twins():
    return {k: Session(Config(**RIG), load_model(str(DATA / f)), DRY, out=lambda *a, **kw: None).twin for k, f in BOARD.items()}


def stream(d):
    t, c = np.array(d["t"]), np.array(d["cmd"])
    tt = np.arange(0.0, t[-1], 1.0 / HZ)
    return np.c_[np.stack([np.interp(tt, t, c[:, j]) for j in range(5)], 1), np.zeros(len(tt))]


def measured_peak(tw, d):
    """The replayer's stall metric (replay.py) from the logged cmd / meas: 1 s high-passed deviation of the TCP and every distal geom, mm."""
    t, c, m = np.array(d["t"]), np.array(d["cmd"]), np.array(d["meas"])
    ref = c - (c[0] - m[0])
    e = m - ref
    ema = e[0].copy()
    pk = 0.0
    for i in range(len(t)):
        if i:
            ema = ema + (1 - math.exp(-(t[i] - t[i - 1]))) * (e[i] - ema)
        pk = max(pk, 1000.0 * float(np.linalg.norm(tw.points_of(ref[i] + (e[i] - ema)) - tw.points_of(ref[i]), axis=1).max()))
    return pk


@pytest.mark.parametrize("name", ["t07", "t10b", "c6f6"])
def test_logged_stall_is_reproduced_and_the_cap_keeps_it_under_the_limit(twins, name):
    d = LOGS[name]
    tw = twins[d["board"]]
    assert d["aborted"]
    mk = measured_peak(tw, d)
    assert mk > 37.0, f"{name}: the log's stall metric is {mk:.1f} mm, the real abort was at 40"             # the replay of the log trips (within the twin's few-mm kinematic difference to the rig's)
    traj = stream(d)
    servo = stall_servo_params("long")
    gt = np.array([tw.sag.gravity_torque(q[:5]) for q in traj])
    model = predicted_stall_peak(traj, 1.0 / HZ, gt, tw.points_of, servo)
    assert abs(model - mk) < 10.0, f"{name}: the fitted model predicts {model:.1f} mm, the log shows {mk:.1f} (fit error: rms 2.6 mm held out, worst 7.5)"
    f, info = stall_scale(traj, 1.0 / HZ, tw, servo, stall_mm=40.0, margin=0.70)
    assert f < 0.95 and info["ok"], info
    assert info["peak"] <= 0.70 * 40.0 + 0.5, info                                                           # the re-timed stream's predicted peak, under the planning margin
    assert predicted_stall_peak(traj, 1.0 / (HZ * f), gt, tw.points_of, servo) <= 0.70 * 40.0 + 0.5       # the same, recomputed independently of stall_scale's own search


def test_a_slow_plan_is_not_touched(twins):
    tw = twins["pre_ruler"]
    d = LOGS["a5_clean"]
    traj = stream(d)
    slow, _ = stall_scale(traj, 1.0 / (HZ * 0.25), tw, stall_servo_params("long"))        # the same path at a quarter of the speed
    assert slow == 1.0


class Plant(MockDriver):
    """An arm whose servos follow the sent command with the fitted long-arm tracking model, its velocity lag scaled by `worst`: the measured pose is the command minus the model's lag, at the elapsed time of each send."""

    def __init__(self, q0, gt, worst):
        super().__init__(q0, lag=1.0)
        prm = dataclasses.replace(FIT_LONG_538, vel_tau_s=tuple(np.array(FIT_LONG_538.vel_tau_s) * worst))
        self.state, self.gt, self.dt = TrackingState(prm), gt, 0.02

    def send_q(self, q6):
        q6 = np.asarray(q6, float)
        self.sent.append(q6.copy())
        self.cmd = q6
        q = q6.copy()
        q[:5] = q6[:5] - self.state.lag(q6[:5], self.gt(q6[:5]), self.dt)
        self.q = q


def drive(cfg, bm, q0, gt):
    """A FULL Session on a Plant (worst case) at q0. The plant integrates one send per plan tick over the elapsed time of that send: the plan's tick over the replay scale."""
    plant = Plant(q0, gt, WORST_CASE)
    s = Session(cfg, bm, FULL, driver=plant, out=lambda *a, **kw: None, sleep=lambda x: None, estop=EStop(use_keyboard=False, use_signal=False))
    run = s.replayer.run

    def run_(plan):
        plant.dt = plan.dt / s.replayer.scale
        return run(plan)
    s.replayer.run = run_
    return s


def hover_a5(margin):
    cfg = Config(stall_margin=margin, **RIG)
    bm = load_model(str(DATA / BOARD["pre_ruler"]))
    s0 = Session(cfg, bm, DRY, out=lambda *a, **kw: None)
    s = drive(cfg, bm, s0.ready, s0.twin.sag.gravity_torque)
    try:
        s.hover_squares(chess.Board(), ["a5"])
        err = None
    except SafetyAbort as e:
        err = str(e)
    return s, err


def c6f6_stream(twins, margin, stall_guard_mm=40.0):
    """The logged c6-f6 command stream (uniform ticks: the log's timestamp jitter alone breaks the speed caps) executed on the worst-case plant, with the cap `margin` and the guard `stall_guard_mm`."""
    d = LOGS["c6f6"]
    t0, c = np.array(d["t"]), np.array(d["cmd"])
    t = np.arange(len(t0)) * float(np.median(np.diff(t0)))
    tt = np.arange(0.0, t[-1], 1.0 / HZ)
    traj = np.c_[np.stack([np.interp(tt, t, c[:, j]) for j in range(5)], 1), np.zeros(len(tt))]
    cfg = Config(**dict(RIG, stall_guard_mm=stall_guard_mm), stall_margin=margin)
    s = drive(cfg, load_model(str(DATA / BOARD[d["board"]])), traj[0], twins[d["board"]].sag.gravity_torque)
    try:
        s.execute(Plan("c6f6", traj, 1.0 / HZ))
        err = None
    except SafetyAbort as e:
        err = str(e)
    return s, err


UNCAPPED_FLOOR_MM = 45.0           # the uncapped peak of the c6-f6 stream on the worst-case plant is 47.7 mm on main and on the long-arm branch (c2cbfd46): 7.7 mm over the 40 mm limit; the floor asserted is 5 mm over it


def test_without_the_cap_the_logged_far_move_stalls_on_the_worst_case_servo(twins):
    s, err = c6f6_stream(twins, margin=0.0)
    assert err is not None and err.startswith("stall:"), (err, s.replayer.max_hp_mm)
    s, err = c6f6_stream(twins, margin=0.0, stall_guard_mm=1000.0)                 # the same run with the guard out of the way: how far over the limit it really is
    assert err is None, err
    assert s.replayer.max_hp_mm >= UNCAPPED_FLOOR_MM, s.replayer.max_hp_mm


def test_with_the_cap_the_logged_far_move_completes_under_the_unchanged_limit(twins):
    s, err = c6f6_stream(twins, margin=0.70)
    assert err is None, err
    assert s.replayer.max_hp_mm < 40.0, s.replayer.max_hp_mm
    assert s.cfg.stall_guard_mm == 40.0                            # the limit is not what changed


def test_with_the_cap_the_far_hover_completes_under_the_unchanged_limit():
    s, err = hover_a5(margin=0.70)
    assert err is None, err
    assert s.replayer.max_hp_mm < 40.0, s.replayer.max_hp_mm
    assert s.cfg.stall_guard_mm == 40.0


def test_stock_arm_default_is_off_and_long_arm_default_is_on():
    assert Config(arm="stock").stall_margin == 0.0 and Config(arm="stock").stall_guard_mm == 40.0         # the stock model (FIT189) was never scored on this metric
    assert Config(arm="long").stall_margin == 0.70
    assert Config(arm="stock", stall_margin=0.5).stall_margin == 0.5


def test_the_cap_never_takes_the_total_scale_below_a_quarter_and_only_warns():
    lines = []
    cfg = Config(**RIG)
    s = Session(cfg, load_model(str(DATA / BOARD["pre_ruler"])), DRY, out=lambda *a, **kw: lines.append(" ".join(map(str, a))))
    plan = s.twin.plan_hover(chess.Board(), ["a5"], s.ready, None, False)
    assert plan.ok
    # under --slow (scale 0.25) the plan is still predicted over the margin at this speed only if the model says so; either way the total scale stays >= 0.25 and nothing is refused
    got = s.reach_capped(plan, 0.25)
    assert got == 0.25
    got = s.reach_capped(plan, 0.5)
    assert 0.25 <= got <= 0.5
    big = dataclasses.replace(plan, traj=np.array(plan.traj) * 1.0, dt=plan.dt / 6.0)       # the same path 6x faster: even x0.25 of that cannot reach the margin
    got = s.reach_capped(big, 1.0)
    assert got == 0.25
    assert any("WARNING (log only" in ln for ln in lines), lines
