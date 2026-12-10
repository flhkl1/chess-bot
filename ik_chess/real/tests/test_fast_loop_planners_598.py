"""#598: the fast stand-ins for the closed loop's slow planner calls (fastmove.jog, hover_at, leave_home, go_home, use_fast_planners), on the long
rig's own twin (wooden set, 42 mm board; builds MuJoCo) and, for the executed path, on #597's clamped-servo plant. Timings are printed (pytest -s)."""
import os
import time
import types
from pathlib import Path

import chess
import numpy as np
import pytest

from real import fastmove as FM

ROOT = Path(__file__).resolve().parents[3]
CFG = ROOT / "calib" / "ik_real_long.json"
pytestmark = pytest.mark.skipif(not (ROOT / "calib" / "piece_profiles_long.json").exists(), reason="needs the long rig's wooden-set profiles")


@pytest.fixture(scope="module")
def tw_cfg():
    from real.boardlayout import load_model
    from real.config import Config
    from real.twin import Twin
    cwd = os.getcwd()
    os.chdir(ROOT)
    try:
        cfg = Config.load(str(CFG))
        tw = Twin(cfg, load_model(cfg.board_model))
    finally:
        os.chdir(cwd)
    FM.set_speeds(cfg)
    yield tw, cfg
    FM.set_speeds(None)


def _fk(tw, q):
    return np.asarray(tw.kin.fk(np.asarray(q, float)[:5])[0], float)


JOGS = [(0.003, 0.0, 0.0), (0.0, 0.0, -0.02), (0.01, 0.005, 0.0), (-0.004, 0.006, 0.01)]


@pytest.mark.parametrize("d", JOGS)
def test_a_fast_jog_ends_on_the_target_in_the_time_of_the_slow_one(tw_cfg, d):
    tw, _ = tw_cfg
    q = np.asarray(tw.ready_q(), float)
    tilt, _ = tw.kin.tilt_yaw_deg(q[:5])
    target = _fk(tw, q) + np.array(d)
    t0 = time.time()
    fast = FM.jog(tw, q, target, tilt, None, 0.15)
    t_fast = time.time() - t0
    t0 = time.time()
    slow = tw.plan_tcp_jog(q, target, tilt, None, 0.15)
    t_slow = time.time() - t0
    print(f"\njog {d}: fast {t_fast * 1000:.0f} ms, slow {t_slow:.2f} s (this CPU); motion {fast.duration_s:.2f} s vs {slow.duration_s:.2f} s")
    assert np.abs(_fk(tw, fast.traj[-1]) - target).max() < 0.001, "the fast jog misses its target by more than 1 mm"
    assert np.abs(fast.traj[0] - q).max() < 1e-9 and np.abs(np.diff(fast.traj[:, 5])).max() < 1e-12      # starts where the arm is, the jaw held
    assert abs(fast.duration_s - slow.duration_s) <= 0.25 * slow.duration_s + 0.1, "the executed time differs from the slow jog's"
    assert t_fast < 0.5 * t_slow + 0.05


def test_a_checked_jog_refuses_a_descent_onto_the_pieces_and_passes_in_the_open(tw_cfg):
    tw, _ = tw_cfg
    b = chess.Board()
    q = np.asarray(tw.ready_q(), float)
    tw._fast_scene = None
    q_h = FM.hover_at(tw, b, tw.L.square_xy("e2"), 0.103, q).traj[-1]
    tilt, yaw = tw.kin.tilt_yaw_deg(q_h[:5])
    p = _fk(tw, q_h)
    down = np.r_[p[:2], float(tw.L.top_at(p[:2])) + 0.015]
    with pytest.raises(FM.FastPlanError, match="mm from something"):
        FM.jog(tw, q_h, down, tilt, yaw, 0.15, board=b)                    # straight down among the pieces at e2: the gripper touches a neighbour
    FM.jog(tw, q_h, p + np.array([0.004, 0.0, 0.01]), tilt, yaw, 0.15, board=b)    # a few mm in the open air above them: clear


def test_hover_at_ends_over_the_point_clear_of_the_pieces(tw_cfg):
    tw, _ = tw_cfg
    q = np.asarray(tw.ready_q(), float)
    for sq in ("e2", "c8"):
        xy = np.asarray(tw.L.square_xy(sq), float)
        t0 = time.time()
        h = FM.hover_at(tw, chess.Board(), xy, 0.103, q, budget_s=120.0)
        print(f"\nhover {sq}: {time.time() - t0:.2f} s (this CPU), motion {h.duration_s:.2f} s")
        end = _fk(tw, h.traj[-1])
        assert np.abs(end[:2] - xy).max() < 0.001 and abs(end[2] - (tw.L.board_top + 0.103)) < 0.001
        assert np.abs(h.traj[0] - q).max() < 1e-9


def test_a_zero_budget_hover_is_refused(tw_cfg):
    tw, _ = tw_cfg
    with pytest.raises(FM.FastPlanError, match="out of planning time"):
        FM.hover_at(tw, chess.Board(), tw.L.square_xy("e2"), 0.103, tw.ready_q(), budget_s=0.0)


def test_leave_home_and_go_home_are_clear_joint_moves_between_the_parking_and_the_ready_pose(tw_cfg):
    from ik_chess.arm import HOME_Q
    tw, _ = tw_cfg
    b = chess.Board()
    ready = np.asarray(tw.ready_q(), float)
    t0 = time.time()
    out = FM.leave_home(tw, b, HOME_Q)
    back = FM.go_home(tw, b, ready, HOME_Q)
    print(f"\nleave_home + go_home {time.time() - t0:.2f} s (this CPU); motion {out.duration_s:.1f} + {back.duration_s:.1f} s")
    assert np.abs(out.traj[0] - np.asarray(HOME_Q, float)).max() < 1e-9 and np.abs(out.traj[-1][:5] - ready[:5]).max() < 1e-6
    assert np.abs(back.traj[-1][:5] - np.asarray(HOME_Q, float)[:5]).max() < 1e-6, "the parking pose is the stock rest pose"
    assert FM._clear(tw, out.traj[1:], ["move"] * (len(out.traj) - 1), ()) is None


def test_use_fast_planners_goes_fast_first_and_falls_back_on_a_refusal(tw_cfg, monkeypatch):
    tw, _ = tw_cfg
    stats, calls = [], []
    slow = types.SimpleNamespace(ok=True, why="slow")
    tw2 = types.SimpleNamespace(**{k: getattr(tw, k) for k in ("kin", "L", "cfg", "player", "mo", "ready_q", "_begin")})
    tw2.plan_tcp_jog = lambda *a, **k: (calls.append("slow jog"), slow)[1]
    tw2.plan_hover = tw2.plan_leave_home = tw2.plan_go_home = tw2.plan_tcp_jog
    FM.use_fast_planners(tw2, stats=stats)
    q = np.asarray(tw.ready_q(), float)
    tilt, _ = tw.kin.tilt_yaw_deg(q[:5])
    p = tw2.plan_tcp_jog(q, _fk(tw, q) + np.array([0.003, 0, 0]), tilt)
    assert p.name == "fast jog" and calls == [] and stats[-1][:2] == ("plan_tcp_jog", True)
    monkeypatch.setattr(FM, "jog", lambda *a, **k: (_ for _ in ()).throw(FM.FastPlanError("no")))
    assert tw2.plan_tcp_jog(q, _fk(tw, q), tilt) is slow and calls == ["slow jog"] and stats[-1][:2] == ("plan_tcp_jog", False)


def test_a_fast_jog_runs_on_the_clamped_plant(tw_cfg):
    """The EXECUTED path, not the planned one: a 2 cm descent jog through the real Replayer on #597's plant (the rig's 6 deg goal clamp, P-load,
    gravity on joint 1, friction): no abort, and the goal never leads the arm by the clamp. NOT claimed for leave_home / go_home: the toy plant's
    gravity (the grasp pose's) stalls the folded-arm joints and the replayer aborts it (tracking error 18 deg); the rig decides those."""
    from real.tests import test_fastgrasp_597 as G
    from real.tests.test_safety_replay import trim_replayer
    tw, _ = tw_cfg
    q = np.asarray(tw.ready_q(), float)
    tilt, _ = tw.kin.tilt_yaw_deg(q[:5])
    plan = FM.jog(tw, q, _fk(tw, q) + np.array([0.0, 0.0, -0.02]), tilt, None, 0.15)
    d = G.ClampedServo(plan.traj[0])
    r = trim_replayer(d, grasp_trim=False, hold_down_cap=0.05, load_of=None)
    r.run(plan)
    lead = np.degrees(np.abs(np.array(d.leads)).max())
    print(f"\njog on the clamped plant: end error {np.degrees(np.abs(d.q[:5] - plan.traj[-1][:5]).max()):.2f} deg, largest goal lead {lead:.1f} deg")
    assert lead < 6.0, f"the goal led the arm by {lead:.1f} deg (the clamp)"


def _on_the_plant(tw, cfg, plan):
    """The plan through the real Replayer on #597's fitted plant, retimed as Session.execute does; wide workspace box (the harness's TCP is a toy)."""
    from real.replay import Replayer
    from real.safety import EStop, retime
    from real.tests import test_fastgrasp_597 as G
    from real.tests.test_safety_replay import lim, tcp_z
    L = lim(ws_xy=(-2, 2, -2, 2), ws_z=(-1, 2), joint_speed=np.radians(np.asarray(cfg.joint_speed_dps, float)), max_speed=float(cfg.max_speed_rad_s))
    plan, _ = retime(plan, L, 1.0)
    d = G.ClampedServo(plan.traj[0])
    t = [0.0]
    Replayer(d, L, tcp_z, EStop(use_keyboard=False, use_signal=False), sleep=lambda x: t.__setitem__(0, t[0] + x), clock=lambda: t[0], log=lambda *a: None,
             hold_correction=np.deg2rad(4.0), grasp_trim=False, hold_down_cap=0.05, load_of=None).run(plan)
    return np.degrees(np.abs(np.array(d.leads)).max()), np.degrees(np.abs(d.q[:5] - plan.traj[-1][:5]).max())


def test_the_home_moves_run_on_the_fitted_plant_without_the_tracking_abort(tw_cfg, monkeypatch):
    """RED at the rig's per-joint caps (the wrist flex lags by 18.9 deg and the replayer aborts: the lead #454 saw on the rig, 20.3 deg); GREEN
    with the 40 deg/s peak leave_home / go_home use (lead 3.1 deg)."""
    from ik_chess.arm import HOME_Q
    from real.safety import SafetyAbort
    tw, cfg = tw_cfg
    ready = np.asarray(tw.ready_q(), float)
    monkeypatch.setattr(FM, "HOME_DPS", 1e3)                                  # the caps of the rig only
    with pytest.raises(SafetyAbort, match="tracking error"):
        _on_the_plant(tw, cfg, FM.leave_home(tw, chess.Board(), HOME_Q))
    monkeypatch.undo()
    for plan in (FM.leave_home(tw, chess.Board(), HOME_Q), FM.go_home(tw, chess.Board(), ready, HOME_Q)):
        lead, end = _on_the_plant(tw, cfg, plan)
        print(f"\nhome move: planned {plan.duration_s:.1f} s, lead {lead:.1f} deg, ends {end:.2f} deg off")
        assert lead < 10.0
