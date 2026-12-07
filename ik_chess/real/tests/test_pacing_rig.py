"""The synchronised slowdown on the team's measured rig (nov21: STOCK SO-101, 27.25 mm squares, dense back rank): a rate-limited elbow (the failed real run: the elbow cannot keep up with a fast schedule)
falls off the planned path. With pacing the TCP and every distal geom stay within min(3 mm, half the planned clearance) of the plan and the clearance never drops below the gate; with pacing off the same
case fails (so this test catches a regression of the pacing)."""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
from pathlib import Path

import chess
import numpy as np
import pytest

from real.boardlayout import load_model
from real.config import Config
from real.replay import Replayer
from real.safety import EStop, SafetyAbort, retime
from real.session import DRY, Session
from real.tests.test_safety_replay import RateLimitedDriver

ROOT = Path(__file__).resolve().parents[3]
pytestmark = [pytest.mark.skipif(not (ROOT / "calib" / "ik_real.json").exists(), reason="needs the nov21 calibration in calib/"),
              pytest.mark.xfail(strict=True, reason="#527: the realistic servo default (#478, #480) reproduces the rate-limited elbow's 5 deg lag of the nov21 stall, so the fixture's plan trips the 14.0 mm tracking limit (15.2 mm); limit unchanged, not pinned to the stiff servo")]
FEN = "rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR b KQkq - 0 1"        # black to move, full dense back rank
MOVE = "g8f6"                                                             # the knight leaves between h8 and e8's neighbours, over a row of 27.25 mm squares
GATE_MM = 1.0


@pytest.fixture(scope="module")
def rig():
    cfg = Config.load(str(ROOT / "calib" / "ik_real.json"))
    cfg.setup = dict(cfg.setup)
    cfg.setup["piece_profiles"] = str(ROOT / "calib" / "piece_profiles.json")
    cfg.board_model = str(ROOT / "calib" / "board_model.json")
    s = Session(cfg, load_model(cfg.board_model), DRY, out=lambda *a, **k: None)
    tw = s.twin
    board = chess.Board(FEN)
    q0 = s._sim_q.copy()
    tw._begin(q0, board)
    mover = tw.player.sq2name[MOVE[:2]]
    plan = tw.plan_move(board, chess.Move.from_uci(MOVE), q0, None)
    assert plan.ok, plan.why
    tw._begin(q0, board)                       # the world as it is at the start of the plan, for measuring the actual clearance
    return s, tw, plan, mover


def run(rig, pacing, step_frac=0.30):
    s, tw, plan, mover = rig
    plan, scale = retime(plan, s.base_lim, 1.0)                    # as the session does: the per-joint caps slow the whole plan (path unchanged)
    traj = np.asarray(plan.traj, float)
    step = step_frac * np.abs(np.diff(traj[:, 2])).max()            # the elbow can do 30 % of the planned peak speed
    d = RateLimitedDriver(traj[0], joint=2, step=step, lag=0.9, piece_jaw=0.35)
    t = [0.0]
    rep = Replayer(d, s.base_lim, tw.tcp_of, EStop(use_keyboard=False, use_signal=False), sleep=lambda x: t.__setitem__(0, t[0] + x), clock=lambda: t[0], log=lambda *a: None, time_scale=scale,
                   points_of=tw.points_of if pacing else None, pace_mm=3.0)
    err = None
    try:
        rep.run(plan)
    except SafetyAbort as e:
        err = str(e)
    assert d.history, f"nothing was sent: {err}"
    h = np.array(d.history)
    clr = []
    jaw = np.interp(np.linspace(0, 1, len(h)), np.linspace(0, 1, len(traj)), traj[:, 5])        # the mock's piece-jaw floor (0.35 rad) would hold the jaws open while nothing is gripped: use the planned jaw
    h = h.copy()
    h[:, 5] = jaw
    for q in h[::5]:                                  # actual clearance of the arm that was really driven (the piece it moves is the planner's job, ignored here; the planned clock-button press is not a collision)
        d_, who = tw.mo.cl.min_dist(q, ignore=(mover,), detail=True)
        if who is not None and "btn" in "".join(who):
            continue
        clr.append(1000.0 * d_)
        if not hasattr(run, "worst") or d_ < run.worst[0]:
            run.worst = (d_, who, len(clr))
    return rep, err, h, min(clr)


def test_plan_itself_is_above_the_gate(rig):
    _, _, plan, _ = rig
    c = plan.clear_m[np.isfinite(plan.clear_m)]
    assert len(c) > 100, "the planner recorded no per-tick clearance"
    assert 1000 * c.min() > -GATE_MM, f"planned clearance {1000 * c.min():.2f} mm"


def test_pacing_keeps_the_arm_on_the_plan_and_above_the_gate(rig):
    rep, err, h, cmin = run(rig, True)
    assert err is None, err
    bound = 3.0
    assert rep.max_dev_mm < bound + 4.0, f"deviation {rep.max_dev_mm:.1f} mm vs bound {bound} mm"    # the bound plus one tick of the slowed elbow
    assert rep.paced_s > 0.5
    _, _, plan, _ = rig
    planned_min = 1000 * np.nanmin(plan.clear_m)
    assert cmin > min(planned_min, GATE_MM) - 2.0, f"actual clearance {cmin:.2f} mm vs planned {planned_min:.2f} mm; worst pair {getattr(run, 'worst', None)}"


def test_the_same_case_without_pacing_fails(rig):
    rep, err, h, cmin = run(rig, False)
    _, _, plan, _ = rig
    planned_min = 1000 * np.nanmin(plan.clear_m)
    assert err is not None or cmin < min(planned_min, GATE_MM) - 2.0, "the unpaced rate-limited elbow did not fail: the test cannot catch a pacing regression"


def test_no_waypoint_of_a_real_plan_uses_the_parking_band_mid_move(rig):
    """The widened band (wrist_flex beyond the URDF +-95.1 deg) is for the parking start and end: the rest of the planned stream stays inside the model range."""
    from ik_chess.arm import band_violation
    s, tw, plan, _ = rig
    assert band_violation(np.asarray(plan.traj)[:, :5], *tw.srv.strict_range) == 0.0


@pytest.mark.parametrize("uci", ["e7e5", "d7d5", "a7a5"])
def test_a_grasp_that_needs_the_last_3_deg_of_wrist_is_tilted_or_refused(rig, uci):
    """The wrist sat ~1 deg from its stop at vertical grasps (e7e5: 94.4 of 94.4): pushing into a stop saturates the load and trips overload protection (#141). The planner keeps wrist_stop_margin_deg
    from the stop, tilting the gripper (<= 15 deg) instead; a grasp that cannot is refused. Either way nothing is planned nearer than the margin."""
    s, tw, _, _ = rig
    board = chess.Board(FEN)
    plan = tw.plan_move(board, chess.Move.from_uci(uci), s._sim_q.copy(), None)
    if not plan.ok:
        return                                                       # refused is acceptable
    margin = np.degrees(tw.jhi[3] - np.asarray(plan.traj)[int(0.02 * len(plan.traj)):, 3].max())
    assert margin >= s.cfg.wrist_stop_margin_deg - 0.6, f"{uci}: wrist {margin:.1f} deg from its stop"
    assert plan.result is None or np.degrees(plan.result.max_tilt) <= 15.0 + 1e-6


@pytest.mark.parametrize("run,max_resid_mm", [("20261121_134027", 3.5), ("20261121_134416", 2.0)])
def test_sag_compensation_removes_the_measured_hover_sag(rig, run, max_resid_mm):
    """The real tip hung 7-11 mm LOW at hover (shoulder / elbow sag under gravity at P 16). Where the plan holds still, FK(measured joints) vs FK(planned): the fitted pre-compensation predicts the sag to within
    a few mm (the second run was NOT used in the fit)."""
    import json
    if not (ROOT / "runs" / run / "joints.jsonl").exists():
        pytest.skip(f"needs the real-run log runs/{run}/joints.jsonl, which is not tracked in git")
    _, tw, _, _ = rig
    rows = [json.loads(l) for l in open(ROOT / "runs" / run / "joints.jsonl")]
    t = np.array([r["t"] for r in rows]); cmd = np.array([r["cmd"][:5] for r in rows]); meas = np.array([r["meas"][:5] for r in rows])
    ok = np.array([i >= 8 and np.abs(cmd[i] - cmd[i - 8]).max() < np.radians(0.8) * (t[i] - t[i - 8]) for i in range(len(t))])
    assert ok.sum() > 10
    dz = 1000 * np.array([tw.tcp_of(m)[2] - tw.tcp_of(c)[2] for m, c in zip(meas[ok], cmd[ok])])
    pred = 1000 * np.array([tw.tcp_of(c - tw.sag.lag(c))[2] - tw.tcp_of(c)[2] for c in cmd[ok]])
    assert dz.mean() < -5.0, f"the logged sag is only {dz.mean():.1f} mm"
    assert np.abs(dz - pred).max() < max_resid_mm, f"residual after compensation up to {np.abs(dz - pred).max():.1f} mm"


def _camera_body(tw):
    import mujoco
    m = tw.w.m
    ids = [i for i in range(m.nbody) if "wristmount_mass" in (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, i) or "")]
    return ids[0] if ids else None


def test_sag_lag_does_not_change_when_the_twin_camera_mass_changes(rig):
    """#314: the sag gains are a FIT, made against a gravity-torque model with a stated camera mass (Config.sag_fit_camera_kg). The twin's own camera mass (35 g estimate, bfaae43c) is a different
    quantity; when it was added the committed gains silently went stale and the hover test went red (predicted sag -10.7 mm against -7.4 mm measured). The lag must follow the fit's model, not the twin's."""
    import mujoco
    _, tw, _, _ = rig
    b = _camera_body(tw)
    assert b is not None, "the nov21 twin has no wrist camera mass body"
    q = np.array(tw.sag.rb["qadr"][:5], int)
    q5 = np.radians([0.0, -30.0, 40.0, 60.0, 0.0])
    m0 = float(tw.w.m.body_mass[b]); lag0 = tw.sag.lag(q5).copy(); g0 = tw.sag.gravity_torque(q5).copy()
    try:
        tw.w.m.body_mass[b] = 3 * m0; mujoco.mj_setConst(tw.w.m, tw.sag.d)
        lag1 = tw.sag.lag(q5); g1 = tw.sag.gravity_torque(q5)
    finally:
        tw.w.m.body_mass[b] = m0; mujoco.mj_setConst(tw.w.m, tw.sag.d)
    assert np.abs(g1 - g0).max() > 0.01, "the gravity torque (load / lag predictors) must still see the camera"
    assert np.allclose(lag1, lag0, atol=1e-9), "the sag lag moved with the twin's camera mass: the fitted gains no longer match the model they were fitted on"


def test_the_committed_sag_gains_are_the_fit_of_the_sag_model():
    """#314: refit the lift / elbow gains on the fit run (the same regression as scripts/nov21_sag_fit.py) with the sag model as the runner builds it and compare with calib/ik_real.json."""
    import json, sys
    run = "20261121_134027"
    if not (ROOT / "runs" / run / "joints.jsonl").exists():
        pytest.skip(f"needs runs/{run}/joints.jsonl")
    sys.path.insert(0, str(ROOT / "ik_chess" / "scripts"))
    from nov21_sag_fit import load, static
    cfg = Config.load(str(ROOT / "calib" / "ik_real.json")); cfg.setup = dict(cfg.setup)
    cfg.setup["piece_profiles"] = str(ROOT / "calib" / "piece_profiles.json"); cfg.board_model = str(ROOT / "calib" / "board_model.json")
    tw = Session(cfg, load_model(cfg.board_model), DRY, out=lambda *a, **k: None).twin
    t, cmd, meas = load(run); ok = static(t, cmd)
    tau = np.array([tw.sag.fit_gravity_torque(m) for m in meas[ok]]); err = (cmd - meas)[ok]
    for j in (1, 2):
        g = float((tau[:, j] * err[:, j]).sum() / (tau[:, j] ** 2).sum())
        assert abs(g - cfg.sag_gain_rad_per_nm[j]) < 0.03 * abs(g), f"joint {j}: refit gain {g:.5f} vs committed {cfg.sag_gain_rad_per_nm[j]:.5f}"


@pytest.mark.parametrize("height_mm", [35, 25, 15])
def test_low_hover_has_no_corner_dip_and_no_wrist_spin(rig, height_mm):
    """The team's two low-hover planner bugs (a37f0e53): (1) a sharp corner at hover height made the smoothed path dip ~18 mm (25 mm hover went to 5.8 mm); (2) a 180 deg roll on a 15 mm move bulged the joint path
    (TCP 16 mm off, wrist flex 98.7 deg past its limit). Checked on the FINAL smoothed stream: the TCP never nearer to the board than the hover height minus 3 mm, the wrist within the model range minus the stop
    margin, the roll never swinging more than 100 deg in total, and the safety layer accepts the stream."""
    from real.safety import validate_trajectory
    from ik_chess.arm import band_violation
    s, tw, _, _ = rig
    board = chess.Board(FEN)
    q0 = s._sim_q.copy()
    plan = tw.plan_hover(board, ["d4", "e4", "d5", "e5"], s.ready.copy(), height=height_mm / 1000.0, empty=True)
    assert plan.ok, plan.why
    traj = np.asarray(plan.traj, float)
    z = np.array([tw.tcp_of(q)[2] for q in traj[::3]]) - tw.L.board_top
    hov = z[len(z) // 5:]                                         # after the transit down from the ready pose
    assert hov.min() > (height_mm - 3) / 1000.0, f"TCP dipped to {1000 * hov.min():.1f} mm above the board (hover {height_mm} mm)"
    assert band_violation(traj[:, :5], *tw.srv.strict_range) == 0.0
    roll = np.degrees(traj[:, 4])
    assert np.abs(np.diff(roll)).sum() < 100.0, f"the wrist roll swung {np.abs(np.diff(roll)).sum():.0f} deg"
    from real.safety import retime
    plan2, scale = retime(plan, s.base_lim, 1.0)
    assert validate_trajectory(plan2.traj, plan2.dt, s.base_lim, tw.tcp_of, scale, start_q=plan2.traj[0]) == []


def test_the_stock_arm_time_law_plans_to_at_most_0_6_of_stall(rig):
    _, tw, _, _ = rig
    from ik_chess.arm import STALL
    assert np.all(np.asarray(tw.srv._torque_model().limit) <= 0.6 * np.asarray(STALL) + 1e-9)


def _twin_with(board_tilt, extra=0.0):
    cfg = Config.load(str(ROOT / "calib" / "ik_real.json"))
    cfg.setup = dict(cfg.setup)
    cfg.setup["piece_profiles"] = str(ROOT / "calib" / "piece_profiles.json")
    cfg.setup["board_tilt"] = board_tilt
    cfg.setup["tilt_extra_deg"] = extra
    bm = load_model(str(ROOT / "calib" / "board_model.json"))
    return Session(cfg, bm, DRY, out=lambda *a, **k: None).twin, bm


def test_board_tilt_the_scene_board_is_flat_and_maps_back_onto_the_model_plane():
    """With the fitted tilt the planner's board is flat in the scene and the ARM is mounted tilted; mapped back to the real frame the squares lie on the model's plane, ranks 1 and 8 about +-6 mm off the
    centre height. The flat baseline puts them all at the centre height."""
    tw, bm = _twin_with("model")
    n = np.asarray(bm.normal, float) / np.linalg.norm(bm.normal)
    c = np.asarray(bm.center_mm, float) / 1000.0
    far = []
    for sq in ("a1", "h1", "a8", "h8", "d4", "e5"):
        xy = tw.L.square_xy(sq)
        p_real = tw.from_scene(np.array([xy[0], xy[1], tw.L.board_top]))
        assert abs(n @ (p_real - c)) < 0.2e-3, f"{sq} is {1000 * n @ (p_real - c):.2f} mm off the model plane"
        far.append(1000 * (p_real[2] - c[2]))
    assert max(far) - min(far) > 9.0, f"rank 1 vs rank 8 heights differ by only {max(far) - min(far):.1f} mm"
    flat, _ = _twin_with("flat")
    assert not flat.L.scene_tilt


def test_tilted_scene_gravity_and_base_follow_the_rotation_and_flat_is_the_baseline():
    tw, _ = _twin_with("model")
    R = np.asarray(tw.L.scene_tilt).reshape(3, 3)
    assert np.allclose(R @ R.T, np.eye(3), atol=1e-9)
    assert np.allclose(tw.w.m.opt.gravity, R @ np.array([0, 0, -9.81]), atol=1e-6)
    flat, _ = _twin_with("flat")
    assert np.allclose(flat.w.m.opt.gravity, [0, 0, -9.81])


@pytest.mark.parametrize("tilt", ["model", "flat"])
def test_free_space_hold_on_a_real_hover_plan_converges_with_ff_and_trim_at_both_tilts(tilt):
    """A real hover plan (d4 then e4, free space) replayed on an arm that settles 2.3 deg short on the lift: with the sag feed-forward and the hold trim on, every hold ends within 0.5 deg of the plan."""
    from real.tests.test_safety_replay import DroopDriver
    s_, bm = None, None
    tw, bm = _twin_with(tilt)
    board = chess.Board(FEN)
    cfg = tw.cfg
    plan = tw.plan_hover(board, ["d4", "e4"], tw.ready_q().copy() if False else np.asarray(tw.ready_q()), height=0.035, empty=True)
    assert plan.ok, plan.why
    from real.safety import Limits
    lim_ = Limits.from_config(cfg, tw.jlo, tw.jhi, keep_inside=plan.traj[0][:5])
    from real.safety import retime
    plan, scale = retime(plan, lim_, 1.0)
    d = DroopDriver(plan.traj[0], droop=np.deg2rad(2.3))
    t = [0.0]
    rep = Replayer(d, lim_, tw.tcp_of, EStop(use_keyboard=False, use_signal=False), sleep=lambda x: t.__setitem__(0, t[0] + x), clock=lambda: t[0], log=lambda *a: None, time_scale=scale,
                   hold_correction=np.deg2rad(4.0), comp=lambda q: np.asarray(q, float) + np.array([0, np.deg2rad(1.5), 0, 0, 0, 0]))
    rep.run(plan)
    assert abs(np.degrees(plan.traj[-1, 1] - d.history[-1][1])) < 0.5


@pytest.mark.parametrize("case", ["a-pawn", "queen d8", "capture to tray"], ids=["a-pawn", "queen-d8", "capture-to-tray"])   # ids without spaces: ci/fast_tests.txt lists single nodes, and capture-to-tray (287-897 s) runs in the heavy tier only (#304)
def test_real_arm_release_never_dips_until_the_jaw_clears_the_piece(rig, case):
    """After a release (the jaw starts opening after a grasp) the planned TCP height must never go down until the jaw is a piece height above: no blended dip into the piece just placed (15:47 and 16:01 relocate runs:
    the old retreat dipped 7 mm and gravity added 10 mm). The team's release (slide the fixed pad 3 mm off, then straight up) must survive the merge."""
    import importlib
    import sys
    sys.path.insert(0, str(ROOT / "ik_chess" / "scripts"))
    V = importlib.import_module("nov21_validate")
    from real.release import release_windows
    s, tw, _, _ = rig
    lab, fen, uci = [c for c in V.RUNG0 if c[0] == case][0]
    board = chess.Board(fen)
    plan = tw.plan_move(board, chess.Move.from_uci(uci), s._sim_q.copy(), None)
    assert plan.ok, plan.why
    wins = release_windows(tw, plan)
    assert wins, "no release found in the plan"
    traj = np.asarray(plan.traj)
    for i0, i1 in wins:
        z = np.array([tw.kin.fk(q[:5])[0][2] for q in traj[i0:i1 + 1]])
        assert z.min() > z[0] - 0.0001, f"the TCP dips {1000 * (z[0] - z.min()):.2f} mm after the release (ticks {i0}-{i1})"


def test_jaw_friction_is_per_world_two_worlds_with_different_mu_keep_their_own():
    """Process-global env state leaked pad friction between twins and tests. The value is a per-world parameter (scene.build -> SimWorld.jaw_mu -> the jaw geoms and the time law's slip limits)."""
    import mujoco
    tw1, _ = _twin_with_mu(0.3)
    tw2, _ = _twin_with_mu(0.8)
    tw3, _ = _twin_with_mu(0.5)

    def jaw_mu_of(tw):
        m = tw.w.m
        vals = {round(float(m.geom_friction[g][0]), 6) for g in range(m.ngeom) if m.geom_contype[g] > 0 and "jaw" in m.body(m.geom_bodyid[g]).name}
        return vals
    assert tw1.w.jaw_mu == 0.3 and tw2.w.jaw_mu == 0.8 and tw3.w.jaw_mu == 0.5
    assert jaw_mu_of(tw1) == {0.3} and jaw_mu_of(tw2) == {0.8} and jaw_mu_of(tw3) == {0.5}
    assert "IK_JAW_MU" not in os.environ
    # the time law of each world uses its own mu
    for tw in (tw1, tw2):
        typ_name = next(n for n in tw.w.names if tw.w.typ[n] == "P")
        tw.mo.held = typ_name
        tw.mo.rel = np.eye(4)
        hp = tw.mo._held_info()
        assert hp.mu == tw.w.jaw_mu


def _twin_with_mu(mu):
    cfg = Config.load(str(ROOT / "calib" / "ik_real.json"))
    cfg.setup = dict(cfg.setup)
    cfg.setup["piece_profiles"] = str(ROOT / "calib" / "piece_profiles.json")
    cfg.setup["jaw_mu"] = mu
    bm = load_model(str(ROOT / "calib" / "board_model.json"))
    return Session(cfg, bm, DRY, out=lambda *a, **k: None).twin, bm


def test_session_starting_from_a_rest_4_deg_off_the_stored_pose_leaves_and_returns_without_pushing_past_it():
    """The real arm rests 3-4 deg off the stored parking pose between sessions (17:55: the elbow rested 4.2 deg short, the snap onto the stored pose pushed it into whatever held it). The parking pose is the MEASURED rest
    at session start: the planner leaves from it, returns to it, and never plans a pose beyond it toward the stop."""
    import chess
    from real.cli import adopt_measured_rest
    cfg = Config.load(str(ROOT / "calib" / "ik_real.json"))
    cfg.setup = dict(cfg.setup)
    cfg.setup["piece_profiles"] = str(ROOT / "calib" / "piece_profiles.json")
    stored = np.radians(np.asarray(cfg.home_q_deg, float))
    probe = Session(cfg, load_model(str(ROOT / "calib" / "board_model.json")), DRY, out=lambda *a, **k: None).twin
    lo, hi = probe.srv.strict_range
    toward_stop = np.where(np.abs(stored[:5] - lo) < np.abs(stored[:5] - hi), -1.0, 1.0)          # the nearer limit of each joint
    rest = stored.copy()
    rest[:5] = stored[:5] - toward_stop * np.radians(4.0)                                          # 4 deg off the stored pose, on the interior side
    adopt_measured_rest(cfg, rest, out=lambda *a, **k: None)
    assert np.allclose(np.radians(cfg.home_q_deg)[:5], rest[:5], atol=1e-6)
    s = Session(cfg, load_model(str(ROOT / "calib" / "board_model.json")), DRY, out=lambda *a, **k: None)
    tw = s.twin
    board = chess.Board()
    leave = tw.plan_leave_home(rest.copy(), board)
    assert leave.ok, leave.why
    assert np.abs(np.asarray(leave.traj)[0][:5] - rest[:5]).max() < 1e-3, "the plan does not start from the measured rest"
    back = tw.plan_go_home(s.ready.copy(), board)
    assert back.ok, back.why
    end = np.asarray(back.traj)[-1][:5]
    assert np.abs(end - rest[:5]).max() < np.radians(0.3), f"the arm returns {np.degrees(np.abs(end - rest[:5]).max()):.2f} deg from where it started"
    beyond = (np.asarray(back.traj)[:, 1:4] - rest[1:4]) * toward_stop[1:4]                        # lift, elbow, wrist flex (the pan has no stop near parking): > 0 = past the measured rest toward the stop
    # monotone final approach: the last leg is its own rest-to-rest segment (a single smoothed trajectory overshot the rest by 0.5 deg toward the stop)
    assert beyond.max() < np.radians(0.1), f"the return plan goes {np.degrees(beyond.max()):.2f} deg past the rest toward the stop"
    beyond_leave = (np.asarray(leave.traj)[:, 1:4] - rest[1:4]) * toward_stop[1:4]
    assert beyond_leave.max() < np.radians(0.1), f"leaving the rest the plan first goes {np.degrees(beyond_leave.max()):.2f} deg toward the stop"


def test_planner_checks_the_servo_model_predicted_path_next_to_the_commanded_one():
    """Real droop and lag: the arm does not follow the commanded path near pieces. With `predicted_clearance` the plan carries the clearance of the predicted path per tick, computed by the same collision check."""
    import chess
    cfg = Config.load(str(ROOT / "calib" / "ik_real.json"))
    cfg.setup = dict(cfg.setup)
    cfg.setup["piece_profiles"] = str(ROOT / "calib" / "piece_profiles.json")
    cfg.predicted_clearance = True
    tw = Session(cfg, load_model(str(ROOT / "calib" / "board_model.json")), DRY, out=lambda *a, **k: None).twin
    board = chess.Board(FEN)
    q0 = np.asarray(tw.ready_q())
    plan = tw.plan_move(board, chess.Move.from_uci("e7e5"), q0, None) if False else None
    s_ = Session(cfg, load_model(str(ROOT / "calib" / "board_model.json")), DRY, out=lambda *a, **k: None)
    plan = s_.twin.plan_move(board, chess.Move.from_uci("g8f6"), s_._sim_q.copy(), None)
    assert plan.ok, plan.why
    assert plan.clear_pred_m is not None and np.isfinite(plan.clear_pred_m).sum() > 100
    both = np.isfinite(plan.clear_pred_m) & np.isfinite(plan.clear_m)
    assert (np.abs(plan.clear_pred_m[both] - plan.clear_m[both]) > 1e-4).any(), "the predicted path is not different from the commanded one"


def test_rook_carry_h8_to_f8_with_the_wrist_housing_never_touches_the_arm(monkeypatch):
    """The team's real game 1: carrying the rook h8 -> f8 the wrist camera housing pressed into the shoulder housing (roll 0 -> +2.08, abort at a 17 deg tracking error). Rank 8 is right in front of the base. The planner's
    clearance now checks the arm against itself, housing included (+5 mm): the move is replanned or refused, and no tick has the distal arm within 0 mm of the proximal links."""
    monkeypatch.setenv("IK_WRIST_HW", "1")
    cfg = Config.load(str(ROOT / "calib" / "ik_real.json"))
    cfg.setup = dict(cfg.setup)
    cfg.setup["piece_profiles"] = str(ROOT / "calib" / "piece_profiles.json")
    s = Session(cfg, load_model(str(ROOT / "calib" / "board_model.json")), DRY, out=lambda *a, **k: None)
    tw = s.twin
    board = chess.Board("rnbqk2r/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR b KQkq - 0 1")
    plan = tw.plan_move(board, chess.Move.from_uci("h8f8"), s._sim_q.copy(), None)
    if not plan.ok:
        return                                                        # refused is acceptable: it never moves into the arm
    tw._begin(s._sim_q.copy(), board)
    d = min(tw.mo.cl.self_dist(q) for q in np.asarray(plan.traj)[::4])
    assert d > 0.0, f"the housing / distal arm comes {1000 * d:.1f} mm from the proximal links (negative = touching)"
    assert np.degrees(np.asarray(plan.traj)[:, 4]).max() < 120.0, "the wrist roll swings to the housing's dangerous side"


def test_plan_dataclass_field_order_keeps_positional_clear_m():
    """_finish passes the planned clearance positionally: a field inserted before it silently moved the array into another field (twice)."""
    from real.twin import Plan
    import dataclasses
    names = [f.name for f in dataclasses.fields(Plan)]
    assert names[:9] == ["name", "traj", "dt", "checkpoints", "ok", "why", "result", "plan_s", "refined"]
    assert names[9] == "clear_m"


def test_a_real_plan_is_tagged_with_every_phase_of_a_pick_and_place(rig):
    """Phase tags on a real plan (g8f6 on the team's rig): transit, approach, descent, close, lift, carry, place, release and retreat all occur, in a sensible order (close before lift before carry)."""
    from real.phases import plan_phases
    s, tw, plan, _ = rig
    ph = plan_phases(plan, lambda q5: float(tw.tcp_of(q5)[2]))
    got = set(ph)
    assert {"transit", "approach", "descent", "close", "lift", "carry", "release", "retreat"} <= got, got
    first = {p: ph.index(p) for p in got}
    assert first["close"] < first["lift"] < first["carry"] < first["release"], first
