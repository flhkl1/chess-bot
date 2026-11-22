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
