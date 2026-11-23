"""SimWorld.put must leave the world consistent: `pos()` (read from the DERIVED xpos) has to report where the piece was just put, and a grasp planned at that position must succeed like one on a naturally scattered piece.
Found by the #192 band sweep: after `put` (qpos only) `pos()` still returned the OLD position until the next mj_forward, so every pick aimed at the stale xy and 'jaw closed on nothing' (the same call pattern is used by
tests that teleport a piece and then plan on pos()). Run from the repo root: python -m pytest ik_chess/tests/test_world_put.py -q   (one world, about 1 GB: dibs)"""
import sys
from pathlib import Path

import chess
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Fail, Skills  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402


@pytest.fixture()          # a fresh world per test: a pick leaves the piece in the jaws, which breaks the next pick in the same world (each yaw passes alone)
def world():
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton", robot_white=True)
    w = SimWorld(L, seed=5, arm="long", offset_frac=0.10, knight_tidy=True)
    w.setup(chess.Board())
    w.reset_arms()
    return w


def test_pos_reports_the_put_position_immediately(world):
    w = world
    name = next(n for n in w.names if n.startswith("w_P_"))
    for dx, dy, yaw in ((0.004, -0.003, 0.0), (-0.006, 0.002, 0.8), (0.0, 0.0, 2.5)):
        target = w.pos(name)[:2] + np.array([dx, dy])
        w.put(name, target, yaw)
        assert np.allclose(w.pos(name)[:2], target, atol=1e-9), f"pos() is stale after put: {w.pos(name)[:2]} vs {target}"


@pytest.mark.parametrize("yaw", [0.0, 0.35, 0.78])
def test_pick_after_put_succeeds_like_a_natural_pick(world, yaw):
    w = world
    name = min((n for n in w.names if n.startswith("w_P_")), key=lambda n: abs("abcdefgh".index(w.meta["piece_start"][n][0]) - 3.5))
    w.reset_arms()
    mo = Skills(w, 0)
    w.put(name, w.L.square_xy(w.meta["piece_start"][name]), yaw)
    try:
        mo.pick(name, w.pos(name)[:2])
    except Fail as e:
        pytest.fail(f"pick after put failed: {e}")
