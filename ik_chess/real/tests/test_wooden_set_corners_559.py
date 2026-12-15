"""#559: the wooden set's 81 mm queen and 73 mm king on the far squares of the 42 mm rig board. test_wooden_set_559 checks every square's grasp / transport heights by IK alone; here the full queen move (pick, carry, place, retreat) is
planned on the twin from each corner, g1 and the two d-file ends, the squares where the taller carry heights bite first (the far rank, the corners nearest the arm's base).
A square that does not plan is a finding for #559: it is reported by the failing parameter, not hidden. Run from ik_chess/: python -m pytest real/tests/test_wooden_set_corners_559.py -q"""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")

import chess
import numpy as np
import pytest

from real.tests.test_wooden_set_559 import make_twin

MOVES = [("queen", m) for m in ("a1a2", "g1g2", "h1h2", "a8a7", "h8h7", "d1d2", "d8d7")] + [("king", m) for m in ("g1g2", "h1h2", "h8h7")]


@pytest.fixture(scope="module")
def tw():
    return make_twin()


@pytest.mark.parametrize("piece,uci", MOVES)
def test_a_lone_wooden_piece_moves_one_square_from(piece, uci, tw):
    mv = chess.Move.from_uci(uci)
    b = chess.Board(None)
    b.set_piece_at(mv.from_square, chess.Piece(chess.QUEEN if piece == "queen" else chess.KING, chess.BLACK))
    b.set_piece_at(chess.E4, chess.Piece(chess.KING, chess.WHITE))     # kings far from every tested square (a board needs them; the planner does not care which)
    if piece == "queen":
        b.set_piece_at(chess.E5, chess.Piece(chess.KING, chess.BLACK))
    b.turn = chess.BLACK
    lh = tw.plan_leave_home(np.array(tw.w.home_q[0], float), chess.Board(None))
    assert lh.ok, lh.why
    p = tw.plan_move(b, mv, np.asarray(lh.traj[-1], float), None)
    assert p.ok, p.why
    assert [k for k, _ in p.result.timeline][:3] == ["pick_start", "grasped", "released"], p.result.timeline


# ---- #568: the same tray test for all four tray moves (the fast tier runs queen-a8a7 from test_go_home_tray_568.py) ----
from real.tests.test_go_home_tray_568 import run_tray_case  # noqa: E402

TRAY_MOVES = [("queen", "a8a7"), ("queen", "h8h7"), ("queen", "d8d7"), ("king", "h8h7")]


@pytest.mark.parametrize("piece,uci", TRAY_MOVES)
def test_go_home_keeps_the_planner_margin_to_every_tray_piece(piece, uci, tw):
    run_tray_case(piece, uci, tw)
