import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import chess
import numpy as np
import pytest

from real.config import Config
from real.driver import MockDriver
from real.safety import EStop, SafetyAbort
from real.session import DRY, FULL, HOVER, PlanFailed, Session
from real.tests.test_boardlayout import make_model

import json
from pathlib import Path
# the stock rig's pad friction, read from its own calibration (the rubber-band pads, 0.8), so this test follows the rig it represents; at the sim default 0.3 (bare printed pads)
# the 17.5 mm collar grasp of the 28 mm pawn ejects the pawn once the contact is rigid (IK_NOSLIP=5): see real/tests/test_pad_friction.py (#260)
RIG_JAW_MU = float(json.loads((Path(__file__).resolve().parents[3] / "calib" / "ik_real.json").read_text())["setup"]["jaw_mu"])
TEAM_SET = {"piece_profiles": "piece_profiles_team.json", "jaw_mu": RIG_JAW_MU}     # the team board is 27.25 mm: its pieces are the measured set, never a library set rescaled to it (#146)
CFG = Config(arm="long", setup=TEAM_SET)
BM = make_model("black", cx=0, cy=242.4, yaw_files=180.0, z=23.5)
AFTER_E4 = chess.Board("rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR b KQkq - 0 1")
NOSLEEP = lambda s: None  # noqa: E731


def sess(mode, driver=None, **kw):
    return Session(CFG, BM, mode, driver=driver, out=lambda *a: None, sleep=NOSLEEP,
                   estop=EStop(use_keyboard=False, use_signal=False), **kw)


def test_dry_run_never_builds_or_needs_a_driver():
    s = sess(DRY)
    rep = s.robot_move(AFTER_E4, chess.Move.from_uci("e7e5"))
    assert rep.plan.ok and not rep.executed
    with pytest.raises(ValueError):
        sess(DRY, driver=MockDriver(np.zeros(6)))
    with pytest.raises(ValueError):
        sess(FULL, driver=None)


def test_dry_run_does_not_import_lerobot():
    import sys
    assert not any(m == "lerobot" or m.startswith("lerobot.") for m in sys.modules)


def test_full_move_streams_to_mock_arm_and_verifies_by_operator():
    s0 = sess(DRY)
    d = MockDriver(s0.ready, lag=1.0, piece_jaw=0.15)   # between the plan's open jaw (17 deg) and the grip
    s = sess(FULL, d, input_fn=lambda p: "y")
    rep = s.robot_move(AFTER_E4, chess.Move.from_uci("e7e5"))
    assert rep.executed and rep.verified and len(d.sent) > 500
    assert s.at_home(d.read_q())                                      # the planner parks the arm at HOME_Q after every move


def test_full_move_aborts_when_jaw_closes_on_nothing():
    s0 = sess(DRY)
    d = MockDriver(s0.ready, lag=1.0)          # no piece in the jaws
    s = sess(FULL, d, input_fn=lambda p: "y")
    with pytest.raises(SafetyAbort, match="closed on nothing"):
        s.robot_move(AFTER_E4, chess.Move.from_uci("e7e5"))
    assert d.holds == 1


def test_a_twin_plan_that_ends_jaw_closed_on_nothing_is_never_streamed_to_the_driver():
    """#336: the twin plans offline before the real arm moves, so a twin miss ('grasp: jaw closed on nothing') means the real arm never touches the piece: the Session raises PlanFailed before
    sending a single command (the Player then re-looks / hands the move over). The 3.4 mm push of the missed close exists only in the simulation."""
    from real.session import PlanFailed
    from real.twin import Plan
    s0 = sess(DRY)
    d = MockDriver(s0.ready, lag=1.0)
    s = sess(FULL, d, input_fn=lambda p: "y")
    s.twin.plan_move = lambda *a, **k: Plan("move e7e5", np.zeros((0, 6)), 0.02, ok=False, why="grasp: jaw closed on nothing")
    with pytest.raises(PlanFailed, match="closed on nothing"):
        s.robot_move(AFTER_E4, chess.Move.from_uci("e7e5"))
    assert len(d.sent) == 0 and d.holds == 0


def test_impossible_move_plan_fails_before_any_command():
    s0 = sess(DRY)
    d = MockDriver(s0.ready, lag=1.0)
    s = sess(FULL, d, input_fn=lambda p: "y")
    with pytest.raises(Exception):
        s.robot_move(chess.Board(), chess.Move.from_uci("a7a5"))      # wrong side to move / illegal
    assert d.sent == []


def test_a_full_move_is_planned_before_the_first_command_and_still_looks_from_the_rest():
    """#336, plan before moving (2026-12-14): from the ready pose the arm still goes home (the before-frames are taken there), out to the ready pose and
    makes the move, in that order; but the move was planned before the first of those commands, once, from where the trip out ends."""
    s0 = sess(DRY)
    d = MockDriver(s0.ready, lag=1.0, piece_jaw=0.15)
    s = sess(FULL, d, input_fn=lambda p: "y")
    log, plan_move, execute = [], s.twin.plan_move, s.execute

    def rec_plan(board, mv, q0, offsets=None):
        log.append(("plan", len(d.sent)))
        return plan_move(board, mv, q0, offsets)

    def rec_run(p, *a, **k):
        log.append(("run", len(d.sent)))
        return execute(p, *a, **k)
    s.twin.plan_move, s.execute = rec_plan, rec_run
    s.views = {"overhead": None}                                         # one camera: every frame is recorded (None: verify asks the operator)
    s._frame = lambda cam="overhead": log.append(("frame", len(d.sent), s.at_home(d.read_q())))
    rep = s.robot_move(AFTER_E4, chess.Move.from_uci("e7e5"))
    assert rep.executed and rep.verified
    assert [e[0] for e in log] == ["plan", "run", "frame", "run", "run", "frame"], log     # plan; home, look, out, move; look
    assert log[0][1] == 0                                                # planned before the first command
    assert log[2][2]                                                     # the before-frame: parked on the rest
    assert s.at_home(d.read_q())


def test_a_full_move_is_planned_again_when_the_arm_stops_short_of_where_it_was_planned_to_start():
    """#336: the move is planned from where the trip out to the ready pose is PLANNED to end; an arm that ends it more than 0.08 rad from there
    (fast_move's test) gets the move planned again from where it stands, before any of the move is sent."""
    s0 = sess(DRY)
    d = MockDriver(s0.ready, lag=1.0, piece_jaw=0.15)
    s = sess(FULL, d, input_fn=lambda p: "y")
    starts, plan_move, execute = [], s.twin.plan_move, s.execute

    class Stop(Exception):
        pass

    def rec_plan(board, mv, q0, offsets=None):
        starts.append((len(d.sent), np.asarray(q0, float).copy()))
        if len(starts) == 2:
            raise Stop
        return plan_move(board, mv, q0, offsets)

    def short(p, *a, **k):
        r = execute(p, *a, **k)
        if p.name == "leave home":
            d.q = d.q + np.array([0.12, 0.0, 0.0, 0.0, 0.0, 0.0])         # the base stopped 7 deg short of the ready pose
        return r
    s.twin.plan_move, s.execute = rec_plan, short
    with pytest.raises(Stop):
        s.robot_move(AFTER_E4, chess.Move.from_uci("e7e5"))
    assert starts[0][0] == 0                                             # the first plan: before any command
    assert np.allclose(starts[1][1][:5], d.read_q()[:5])                 # the second: from where the arm stands


def test_no_way_home_means_not_one_command_not_even_the_lift():
    """#336: with no path home (and no 50 mm lift either) the move stops before anything moves; snap_home used to lift first, then stop."""
    from real.twin import Plan
    s0 = sess(DRY)
    d = MockDriver(s0.ready, lag=1.0)
    s = sess(FULL, d, input_fn=lambda p: "y")
    s.twin.plan_go_home = lambda *a, **k: Plan("go home", np.zeros((0, 6)), 0.02, ok=False, why="no path home from here")
    s.twin.plan_joint_move = lambda *a, **k: Plan("onto the parking pose", np.zeros((0, 6)), 0.02, ok=False, why="no path home from here")   # near the rest: the small move
    s.twin.plan_tcp_jog = lambda *a, **k: Plan("jog", np.zeros((0, 6)), 0.02, ok=False, why="no lift either")
    s.twin.plan_move = lambda *a, **k: pytest.fail("the move must not be planned when the way home already failed")
    with pytest.raises(PlanFailed, match="no path home"):
        s.robot_move(AFTER_E4, chess.Move.from_uci("e7e5"))
    assert d.sent == [] and d.holds == 0


def test_hover_mode_never_changes_gripper_and_stays_high():
    s0 = sess(DRY)
    d = MockDriver(s0.ready, lag=1.0)
    s = sess(HOVER, d)
    rep = s.robot_move(AFTER_E4, chess.Move.from_uci("e7e5"))
    sent = np.array(d.sent)
    assert rep.executed and rep.plan is None
    assert np.abs(sent[:, 5] - s0.ready[5]).max() < 1e-6
    z = np.array([s.twin.tcp_of(q[:5])[2] for q in sent[::10]])
    assert z.min() - 0.006 > s.twin.L.board_top + 0.063 * s.twin.L.piece_scale      # the jaw tip stays above a king


def test_slow_mode_caps_speed_and_stretches_time():
    s = sess(DRY, slow=True)
    assert s.scale <= 0.25
    d = MockDriver(sess(DRY).ready, lag=1.0, piece_jaw=0.15)   # between the plan's open jaw (17 deg) and the grip
    s = sess(FULL, d, slow=True, input_fn=lambda p: "y")
    t = [0.0]
    s.replayer.sleep = lambda x: t.__setitem__(0, t[0] + x)
    s.replayer.clock = lambda: t[0]
    rep = s.robot_move(AFTER_E4, chess.Move.from_uci("e7e5"))
    assert t[0] > 3.5 * rep.plan.duration_s           # slow mode: the plan took about 4x as long


def test_hover_test_all_squares_dry():
    s = sess(DRY)
    s.hover_squares(AFTER_E4, ["a1", "h8", "e4"], empty=True, height=0.04)


@pytest.mark.xfail(strict=True, reason="#523: open-loop stock-arm grasp misses under the realistic servo default (#478, #480): the pawn is not on d5 afterwards")
def test_game_loop_with_scripted_inputs():
    it = iter(["e4", "d7d5", "q"])
    s = sess(DRY, input_fn=lambda p: next(it))
    board, reps = s.play_game()
    assert board.fullmove_number >= 2 and len(reps) == 1


def test_touch_verification_with_mock_arm_recovers_the_jogs():
    from real.touch import touch_verify
    s0 = sess(DRY)
    d = MockDriver(s0.ready, lag=1.0)
    # the operator moves the jaw 2 mm in +x at every corner: the true board is 2 mm further in +x than the model says
    it = iter(["x+2", "", "x+2", "", "x+2", ""])
    s = sess(FULL, d, input_fn=lambda p: next(it))
    new, rep = touch_verify(s, hover_mm=1.5)
    assert new is not None, rep
    assert abs(rep["shift_mm"][0] - 2.0) < 0.6 and abs(rep["shift_mm"][1]) < 0.6 and abs(rep["dz_mm"]) < 0.8
    assert abs(new.square_center("e4")[0] - BM.square_center("e4")[0] - 2.0) < 0.6


def test_touch_abort_returns_none():
    from real.touch import touch_verify
    d = MockDriver(sess(DRY).ready, lag=1.0)
    s = sess(FULL, d, input_fn=lambda p: "abort")
    new, rep = touch_verify(s)
    assert new is None and rep["aborted"]


def test_estop_pressed_while_planning_is_not_forgotten():
    d = MockDriver(sess(DRY).ready, lag=1.0, piece_jaw=0.15)   # between the plan's open jaw (17 deg) and the grip
    s = sess(FULL, d, input_fn=lambda p: "y")
    s.estop.trip()
    with pytest.raises(SafetyAbort, match="E-STOP"):
        s.robot_move(AFTER_E4, chess.Move.from_uci("e7e5"))
    assert d.sent == []


def test_abort_never_releases_torque_and_finish_asks_first():
    d = MockDriver(sess(DRY).ready, lag=1.0)         # no piece: the grasp check aborts
    s = sess(FULL, d, input_fn=lambda p: "y")
    with pytest.raises(SafetyAbort):
        s.robot_move(AFTER_E4, chess.Move.from_uci("e7e5"))
    s.close()
    assert getattr(d, "released", 0) == 0 and d.holds == 1
    d2 = MockDriver(sess(DRY).ready, lag=1.0)
    ans = iter(["n"])
    s2 = sess(FULL, d2, input_fn=lambda p: next(ans))
    s2.finish()
    assert getattr(d2, "released", 0) == 0
    s3 = sess(FULL, MockDriver(sess(DRY).ready, lag=1.0), input_fn=lambda p: "y")
    s3.finish()
    assert s3.driver.released == 1


@pytest.mark.parametrize("arm", ["long"])      # #443 (the stock folded HOME_Q is outside the long arm's lift range) is fixed: the session moves such joints inside first (PR #610)
def test_session_can_start_from_the_folded_rest_pose(arm):
    from arm import mapping as J
    cfg = Config(arm=arm, setup=TEAM_SET)
    home = np.append(J.HOME_Q, J.grip_qpos_for_gap(J.HOME_GAP))
    d = MockDriver(home, lag=1.0)
    s = Session(cfg, BM, FULL, driver=d, out=lambda *a: None, sleep=NOSLEEP, estop=EStop(use_keyboard=False, use_signal=False))
    s.go_ready()
    q = d.read_q()
    # from the stock folded pose the session first parks the arm on ITS rest (the long arm's rest_q, roll -68.75 deg), then leaves home; the wrist roll is free at the
    # hover pose and leave_home does NOT swing it (motion.leave_home: r[4] = q0[4]): the other four joints reach the ready pose, the roll stays at the parking pose's
    assert np.abs(q[:4] - s.ready[:4]).max() < 0.05 and abs(q[4] - s.home[4]) < 0.05 and len(d.sent) > 50


def test_touch_jog_caps():
    from real.touch import touch_verify
    d = MockDriver(sess(DRY).ready, lag=1.0)
    it = iter(["x+9", "z-3", "z-0.5", "z-0.5", "abort"])
    msgs = []
    s = Session(CFG, BM, FULL, driver=d, out=msgs.append, sleep=NOSLEEP, estop=EStop(use_keyboard=False, use_signal=False),
                input_fn=lambda p: next(it))
    touch_verify(s, hover_mm=1.5)
    assert any("at most" in m for m in msgs) and any("z limit" in m or "refusing" in m for m in msgs)


@pytest.mark.xfail(strict=True, raises=SafetyAbort, reason="#442: on the long arm the session trajectory drives wrist_flex to the 94 deg limit (this test ran on the removed 50/50 arm before)")
def test_wrist_refinement_is_wired_and_falls_back_when_rejected():
    import cv2
    from real import refine as R
    from real.camera_mock import make_wrist_cam
    from real.tests.test_handeye import true_mount
    s0 = sess(DRY)
    d = MockDriver(s0.ready, lag=1.0, piece_jaw=0.15)   # between the plan's open jaw (17 deg) and the grip
    K = np.array([[826.0, 0, 640], [0, 826.0, 360], [0, 0, 1]])
    cfg = Config(arm="long", wrist_refine=True, setup=TEAM_SET)
    holder = {}
    cam = make_wrist_cam(lambda: holder["s"], d, true_mount(), K, piece_xy_offset=(0.003, -0.004))
    msgs = []
    s = Session(cfg, BM, FULL, driver=d, rig={"wrist": cam}, wrist_mount=true_mount(), wrist_K=K, out=msgs.append,
                sleep=NOSLEEP, estop=EStop(use_keyboard=False, use_signal=False), input_fn=lambda p: "y")
    holder["s"] = s
    offs = s.wrist_offsets(AFTER_E4, chess.Move.from_uci("e7e5"))
    assert any("wrist refine e7" in m for m in msgs), msgs          # the locator really ran on a frame
    print([m for m in msgs if "wrist refine" in m])
    assert offs is None or (set(offs) <= {"e7"} and all(np.isfinite(v).all() for v in offs.values()))
