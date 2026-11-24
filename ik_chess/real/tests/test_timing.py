"""The ONE timing law (real/timing.py, #147): per-segment TOPP under the real limits, closed loop on the predicted guards. Ports the old per-segment test (one fast stretch no longer slows the whole plan, no joint
exceeds its cap) and the clearance-aware tests (slow only where the planned clearance is small), and adds the strict per-tick cap check on the SMOOTHED stream.
Run from ik_chess/: python -m pytest real/tests/test_timing.py -q   (MuJoCo twin, ~2 min)"""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import numpy as np
import pytest

from real.config import Config
from real.timing import TimingParams, retime_plan
from real.twin import Plan, Twin
from real.tests.test_boardlayout import make_model

DT = 0.02
CAPS = np.array([0.8, 0.8, np.radians(20.0), 0.8, 0.8])       # the stock arm's measured-safe caps: 0.8 rad/s, the elbow 20 deg/s


@pytest.fixture(scope="module")
def twin():
    cfg = Config(arm="extended")
    bm = make_model("black", cx=0.0, cy=242.4, yaw_files=180.0, z=0.0235 * 1000)
    return Twin(cfg, bm)


def prm(**kw):
    return TimingParams(vmax=CAPS.copy(), max_speed=0.8, **kw)


def path(twin, n=400, fast=True):
    """A joint-space path from the ready pose with ONE fast stretch in the middle (the shape that made the first real game run at x0.24)."""
    q0 = twin.ready_q()
    q1 = q0 + np.array([0.35, -0.25, 0.30, 0.20, 0.0, 0.0])
    u = np.concatenate([np.linspace(0, 0.1, n // 4), np.linspace(0.1, 0.8, n // 8), np.linspace(0.8, 1.0, n - n // 4 - n // 8)]) if fast else np.linspace(0, 1, n)
    return q0 + u[:, None] * (q1 - q0)


def plan_of(traj, kind="move", clear=0.2, ck=()):
    n = len(traj)
    return Plan(name="t", traj=np.asarray(traj, float), dt=DT, checkpoints=list(ck), clear_m=np.full(n, clear), kinds=[kind] * n)


def uniform_duration(traj):
    v = np.abs(np.diff(traj[:, :5], axis=0)).max(0) / DT
    return len(traj) * DT / min(1.0, float((CAPS / np.maximum(v, 1e-12)).min()))


def test_no_smoothed_tick_exceeds_any_joint_cap(twin):
    """The safety layer measures the per-tick speed of the stream it is given: the smoothing must not leave any joint above its cap by even 0.1 % (the first run had the elbow at 20.0-20.4 deg/s: 12 of 18 plans rejected)."""
    traj = path(twin)
    new, rep = retime_plan(plan_of(traj), twin, prm())
    v = np.abs(np.diff(new.traj[:, :5], axis=0)).max(0) / new.dt
    assert (v <= CAPS + 1e-9).all(), (v, CAPS)
    assert np.allclose(new.traj[0], traj[0]) and np.abs(new.traj[-1] - traj[-1]).max() < 1e-6        # same path, same ends
    assert np.isfinite(new.traj).all() and len(new.traj) == len(new.kinds) == len(new.clear_m)


def test_one_fast_stretch_does_not_slow_the_whole_plan(twin):
    """The first real game: one stretch over the cap slowed every move to x0.24. Per-segment timing must beat the uniform slowdown clearly."""
    traj = path(twin)
    new, rep = retime_plan(plan_of(traj), twin, prm())
    T_new = len(new.traj) * DT
    T_uni = uniform_duration(traj)
    assert T_new < 0.75 * T_uni, (T_new, T_uni)


def test_slows_only_where_the_planned_clearance_is_small(twin):
    traj = path(twin, fast=False)
    free, _ = retime_plan(plan_of(traj, "move", 0.2), twin, prm())
    tight, rep = retime_plan(plan_of(traj, "approach", 0.006), twin, prm())          # 6 mm of planned clearance near a piece: the near-piece guard is max(5 mm, 3 mm)
    assert len(tight.traj) > 1.25 * len(free.traj), (len(tight.traj), len(free.traj))
    v = np.abs(np.diff(tight.traj[:, :5], axis=0)).max(0) / tight.dt
    assert (v <= CAPS + 1e-9).all()


def test_the_predicted_guards_hold_on_the_new_stream(twin):
    """The closed loop: the predicted high-passed deviation stays under the guard limit (stall 40 mm free; max(5 mm, half the clearance) near pieces) on every tick."""
    from real.timing import guard_trace
    p = prm()
    for kind, clear in (("move", 0.2), ("approach", 0.012)):
        plan = plan_of(path(twin), kind, clear)
        new, rep = retime_plan(plan, twin, p)
        idx, hp, lim = guard_trace(new.traj, new.dt, new.kinds, new.clear_m, twin, p)
        assert (hp <= lim).all(), (kind, float((lim - hp).min()))


def test_checkpoints_are_reindexed_to_the_same_pose(twin):
    traj = path(twin)
    ck = [(300, -0.04, "grasp x")]
    new, _ = retime_plan(plan_of(traj, ck=ck), twin, prm())
    assert len(new.checkpoints) == 1
    i = new.checkpoints[0][0]
    assert np.abs(new.traj[i, :5] - traj[300, :5]).max() < 0.02, "the checkpoint must still sit at the pose the plan wanted"


def test_gripper_only_stretch_keeps_the_planner_duration_over_the_jaw_scale(twin):
    q = twin.ready_q()
    traj = np.vstack([np.tile(q, (10, 1)), np.tile(q, (60, 1))])
    traj[10:, 5] = q[5] - np.linspace(0, 0.4, 60)
    new, rep = retime_plan(plan_of(traj), twin, prm(jaw_scale=0.25))
    jaw = [r for r in rep if r["kind"] == "jaw"]
    assert jaw and abs(jaw[0]["T_new"] - jaw[0]["T_old"] / 0.25) < 2 * DT
    assert (np.abs(np.diff(new.traj[:, :5], axis=0)) < 1e-9).all()


def test_a_still_plan_stays_still(twin):
    q = twin.ready_q()
    new, rep = retime_plan(plan_of(np.tile(q, (30, 1))), twin, prm())
    assert np.abs(new.traj - q).max() < 1e-9


def test_the_timing_law_runs_on_the_fitted_tracking_model(twin):
    """#189: TimingParams.servo = the fitted tracking model (hysteresis + droop + velocity lag) drives the guard prediction. Its stick zone is a step the speed does not remove, so near a piece (clearance 12 mm, limit 6 mm)
    the closed loop may end with predicted exceedances; the test only requires that the law runs, keeps the path and the caps, and reports the closed-loop passes."""
    from real.servo_model import FIT189
    p = prm(servo=FIT189)
    plan = plan_of(path(twin), "approach", 0.012)
    new, rep = retime_plan(plan, twin, p)
    assert rep[-1]["kind"] == "summary" and rep[-1]["passes"]
    assert np.abs(new.traj[-1, :5] - plan.traj[-1, :5]).max() < 1e-6
    v = np.abs(np.diff(new.traj[:, :5], axis=0)).max(0) / new.dt
    assert (v <= CAPS + 1e-9).all()
