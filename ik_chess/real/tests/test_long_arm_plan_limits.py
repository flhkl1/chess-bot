"""#407 (long arm, real runner): the real runner's planner and safety layer on the LONG arm must keep the POWERED shoulder_lift inside [-55, +75] deg (scene.LIFT_PLAN_LIMIT_LONG / LIFT_PLAN_UPPER_LONG), whatever
the config says. Twin() narrowed the planner's limits from the import-time range, which threw the arm-specific -55 floor away: the planner floor became max(-100, -57.01) + 1.11 = -55.9 deg
and a white e2e4 plan reached -55.9 (dibs 9218). No hardware."""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")

import numpy as np
import pytest

from ik_chess import arm as A
from ik_chess.scene import LIFT_PLAN_LIMIT_LONG, LIFT_PLAN_UPPER_LONG
from real.config import Config
from real.tests.test_boardlayout import make_model
from real.twin import Twin

BM = make_model("white", cx=0.0, cy=100 + 38.835 + 4 * 57.0, yaw_files=0.0, sq=57.0, z=12.0)


def _long_twin(**kw):
    cfg = Config(arm="ext:140,150", robot_color="white", workspace_xy_m=(-0.35, 0.35, 0.0, 0.70), **kw)
    return Twin(cfg, BM)


def test_long_arm_planner_lift_limits_are_the_powered_limits_without_any_config_help():
    tw = _long_twin()                                         # no shoulder_lift_max_deg in the config
    assert A.LO[1] >= LIFT_PLAN_LIMIT_LONG - 1e-9, f"planner lift floor {np.degrees(A.LO[1]):.2f} deg is below the powered floor {np.degrees(LIFT_PLAN_LIMIT_LONG):.0f}"
    assert A.HI[1] <= LIFT_PLAN_UPPER_LONG + 1e-9, f"planner lift ceiling {np.degrees(A.HI[1]):.2f} deg is above {np.degrees(LIFT_PLAN_UPPER_LONG):.0f}"


def test_long_arm_safety_layer_clamps_lift_at_the_powered_limits_too():
    from real.safety import Limits
    tw = _long_twin()
    lim = Limits.from_config(tw.cfg, tw.jlo, tw.jhi, keep_inside=A.HOME_Q)
    assert lim.lo[1] >= LIFT_PLAN_LIMIT_LONG - 1e-9, f"safety floor {np.degrees(lim.lo[1]):.2f} deg"
    assert lim.hi[1] <= LIFT_PLAN_UPPER_LONG + 1e-9, f"safety ceiling {np.degrees(lim.hi[1]):.2f} deg"


def test_stock_arm_limits_are_unchanged_by_the_long_arm_rule():
    cfg = Config(arm="stock", robot_color="white")
    Twin(cfg, make_model("white", cx=0, cy=240, yaw_files=0.0, sq=30.9, z=12.0))
    assert np.degrees(A.LO[1]) < -90 and np.degrees(A.HI[1]) > 90       # the model's own +-100 deg range (minus the margins), no long-arm limit


# ---------------------------------------------------------------------------------------------- wrist roll (the camera's cable)
def test_validate_trajectory_refuses_a_231_degree_roll_swing():
    from real.safety import Limits, validate_trajectory
    cfg = Config(arm="ext:140,150")
    assert cfg.max_roll_range_deg == 180.0                      # a long arm defaults to a 180 deg roll range per plan
    assert Config(arm="stock").max_roll_range_deg == 0.0         # the stock rig is unchanged
    lim = Limits.from_config(cfg, np.full(5, -3.0), np.full(5, 3.0))
    lim.ws_xy, lim.ws_z = (-9, 9, -9, 9), (-9, 9)
    traj = np.zeros((200, 6))
    traj[:, 4] = np.radians(np.r_[np.linspace(-68.8, 161.7, 100), np.linspace(161.7, 11.2, 100)])     # the e2e4 plan of dibs 9271
    bad = validate_trajectory(traj, 0.02, lim, lambda q: np.zeros(3), 0.25)
    assert any("wrist roll travels 23" in b for b in bad), bad
    traj[:, 4] = np.radians(np.linspace(-68.8, 11.2, 200))
    assert not any("wrist roll" in b for b in validate_trajectory(traj, 0.02, lim, lambda q: np.zeros(3), 0.25))


PIECE_JAW = -0.115          # rad (-6.6 deg): where a pawn in the pads stops the mock jaw. The replayer's grasp check (real/replay.py, stall mode) calls a jaw that stops wider than the twin's planned pinch + 6 deg a miss, and judges a jaw that reaches the closing command (here -7.7 deg) a miss too; the old 0.15 rad (+8.6 deg) was 20 deg wider than the twin's pawn pinch (-11.4 deg) and the check aborted a correct grasp (#616)


def _e2e4_mock(**kw):
    import chess
    from real.driver import MockDriver
    from real.safety import EStop
    from real.session import DRY, FULL, Session
    cfg = Config(arm="ext:140,150", robot_color="white", workspace_xy_m=(-0.35, 0.35, 0.0, 0.70), **kw)
    es = EStop(use_keyboard=False, use_signal=False)
    s0 = Session(cfg, BM, DRY, slow=True, out=lambda *a: None, estop=es)
    d = MockDriver(np.append(s0.home[:5], s0.ready[5]), lag=1.0, piece_jaw=PIECE_JAW)
    s = Session(cfg, BM, FULL, slow=True, driver=d, out=lambda *a: None, sleep=lambda x: None, input_fn=lambda p: "y", estop=es)
    return d, s, chess


@pytest.mark.slow
def test_white_e2e4_on_the_long_arm_stays_above_the_powered_floor_and_rolls_the_camera_cable_well_under_180_degrees():
    """Before the lift-limit fix the default long config planned lift -55.9 deg AND a 231 deg wrist roll (-68.8 -> +161.7 -> +11.2) for e2e4 (dibs 9271); with the -55 floor restored the same
    move plans lift >= -52 and a roll range of 80 deg (dibs 9299). Run through the mock arm: the safety layer validates and streams the whole plan."""
    from real.dec10_settings import dec10_env
    with dec10_env():          # the rig's own twin: main's servo-lag model never ran on the arm (#615)
        d, s, chess = _e2e4_mock()
        s.robot_move(chess.Board(), chess.Move.from_uci("e2e4"))
    S = np.degrees(np.asarray(d.sent))
    assert len(S) > 300
    assert S[:, 1].min() >= -55.0 - 1e-6, S[:, 1].min()
    assert np.ptp(S[:, 4]) < 120.0, np.ptp(S[:, 4])
