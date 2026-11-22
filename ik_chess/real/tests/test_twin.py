import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import chess
import numpy as np
import pytest

from real.config import Config
from real.twin import Twin
from real.tests.test_boardlayout import make_model


@pytest.fixture(scope="module")
def twin():
    cfg = Config(arm="extended")
    bm = make_model("black", cx=0.0, cy=242.4, yaw_files=180.0, z=0.0235 * 1000)
    return Twin(cfg, bm)


def test_ready_pose_reachable(twin):
    q = twin.ready_q()
    assert q.shape == (6,) and np.isfinite(q).all()
    assert twin.tcp_of(q)[2] > 0.1


@pytest.mark.xfail(strict=True, reason="#172: Twin.plan_move e7e5 fails 'grasp: jaw closed on nothing' on nov21-int")
def test_plan_pawn_move_dry(twin):
    q0 = twin.ready_q()
    b = chess.Board()
    b.push_uci("e2e4")
    plan = twin.plan_move(b, chess.Move.from_uci("e7e5"), q0)
    print(plan.summary())
    assert plan.ok, plan.why
    assert len(plan.traj) > 200 and plan.checkpoints
    assert np.abs(plan.traj[0] - q0).max() < 1e-6


# ---- the wrist camera's housing (game 1, 2026-11-21 18:49: it hit the shoulder carrying the rook h8-f8) ------------------
T_GRIPPER_CAM = [[0.98109, -0.09591, -0.16815, 0.00305], [-0.17676, -0.79796, -0.57621, 0.04876],
                 [-0.07891, 0.59503, -0.79982, -0.06772], [0.0, 0.0, 0.0, 1.0]]          # calib/wrist_hand_eye.json, 15:01
HOUSING = {"box_cam_mm": [-16, 36, -33, 25, -26, 6], "bracket_mm": [[[0, 20, -10], [10, 40, -38], 6]]}
REST_DEG = [-2.9, -99.83, 89.64, -99.94, 11.8, -9.5]                                        # Jack's parking pose
STALL = [-0.42, -0.591, 0.625, 1.543, 2.078, -0.022]                                         # measured at t=291.4


@pytest.fixture(scope="module")
def housed(tmp_path_factory):
    import json
    he = tmp_path_factory.mktemp("he") / "wrist_hand_eye.json"
    he.write_text(json.dumps({"T_gripper_cam": T_GRIPPER_CAM}))
    cfg = Config(arm="stock", hand_eye=str(he), home_q_deg=REST_DEG, wrist_roll_max_deg=57.0,
                 setup={"wrist_housing": HOUSING, "arm_raise": 0.0431})
    bm = make_model("black", cx=-12.2, cy=250.8, yaw_files=180.0, z=13.5)
    return Twin(cfg, bm)


def test_housing_is_in_the_twin_and_checked_against_the_arm(housed):
    from ik_chess.arm import HOME_Q
    cl = housed.mo.cl
    assert [cl.pm.geom(g).name for g in cl.mount_g] == ["r0_wristmount_0", "r0_wristmount_1"]
    d, who = cl.min_dist(np.r_[HOME_Q[:5], 0.0], detail=True)
    assert d > 0.005, who                                    # parked: clear of the arm
    d, who = cl.min_dist(np.array(STALL), detail=True)
    assert d < 0 and "wristmount" in who[0], who             # the pose the real arm stalled in reads as a collision


def test_wrist_roll_ceiling_reaches_planner_and_safety(housed):
    from ik_chess import arm as _arm
    assert housed.jhi[4] <= np.radians(57.0) + 1e-9           # the safety limits (Session builds Limits from jlo/jhi)
    assert _arm.HI[4] < np.radians(57.0)                      # the planner's IK clip
