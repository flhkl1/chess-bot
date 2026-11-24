"""The harness invariant `no_tunnelling` (requested by board-surface): after every sampled tick and at the end of a play, each piece's lowest point is at least the local board surface minus 1 mm and at least the floor plane minus
0.5 mm, else it fails loudly with the piece name and square. A roll-up-board pawn ended 22 mm under the surface and only showed up as 'target not occupied'. One world (about 1 GB): dibs."""
import sys
from pathlib import Path

import chess
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402
from simtest.invariants import INVARIANTS, Gates  # noqa: E402
from simtest.runner import Ctx  # noqa: E402
from simtest.trace import StreamTrace, piece_margins  # noqa: E402


@pytest.fixture()
def world():
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton", robot_white=True)
    w = SimWorld(L, seed=5, arm="long", offset_frac=0.10, knight_tidy=True)
    w.setup(chess.Board())
    w.reset_arms()
    return w


def _check(w, tr=None):
    return INVARIANTS["no_tunnelling"](tr or StreamTrace(), Ctx(None, w, [], None, None, Gates()))


def test_a_normal_board_has_no_tunnelling(world):
    worst = piece_margins(world)[0]
    assert worst[0] >= 0.0, worst
    assert _check(world) == []


def test_a_piece_pushed_through_the_board_fails_with_its_name_and_square(world):
    name = next(n for n in world.names if n.startswith("w_P_"))
    xy = world.pos(name)[:2]
    world.put(name, xy, 0.0, z=world.L.board_top - 0.022)          # 22 mm under the surface, like the roll-up pawn
    v = _check(world)
    assert len(v) == 1 and v[0].name == "no_tunnelling" and name in v[0].msg and "square" in v[0].msg, v
    assert "mm below" in v[0].msg


def test_a_piece_below_the_floor_plane_fails(world):
    name = next(n for n in world.names if n.startswith("b_P_"))
    world.put(name, (1.0, 1.0), 0.0, z=-0.01)                       # off the board, 10 mm under the floor
    v = _check(world)
    assert v and name in v[0].msg, v


def test_a_sampled_tick_with_a_tunnelled_piece_is_reported_even_if_the_end_state_is_fine(world):
    tr = StreamTrace()
    tr.pmargin.append((7, -18.5, "w_P_3", "d2"))
    v = _check(world, tr)
    assert v and "w_P_3" in v[0].msg and v[0].tick == 7
