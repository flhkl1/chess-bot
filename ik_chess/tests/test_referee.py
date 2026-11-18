"""Referee (Art. 7.5) tests with scripted human moves. Run: python -m pytest ik_chess/tests/test_referee.py -q (from ik_chess/)"""
import sys
from pathlib import Path

import chess

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.referee import Referee, occupancy  # noqa: E402


def after(board, uci, letters=True):
    b = board.copy()
    b.push_uci(uci)
    return occupancy(b, letters)


def test_legal_move_lets_robot_move_and_pushes():
    r = Referee(chess.Board())
    v = r.submit(after(r.board, "e2e4"))
    assert v.kind == "legal" and v.robot_may_move and r.board.fullmove_number == 1 and r.board.turn is chess.BLACK


def test_scripted_illegal_move_blocks_robot_and_announces():
    r = Referee(chess.Board())
    obs = occupancy(r.board)
    obs["e5"], obs["e2"] = obs.pop("e2"), None        # pawn e2 -> e5 (three squares)
    obs = {k: v for k, v in obs.items() if v}
    v = r.submit(obs)
    assert v.kind == "illegal" and not v.robot_may_move and v.article == "7.5.1" and "will not move" in v.announce and v.extra_time_s == 120
    assert r.board.fen() == chess.Board().fen()        # position reinstated (never pushed)


def test_second_illegal_move_loses():
    r = Referee(chess.Board())
    bad = occupancy(r.board)
    bad["e5"] = bad.pop("e2")
    assert r.submit(bad).kind == "illegal"
    assert r.submit(bad).kind == "lost"


def test_correction_after_illegal_is_accepted():
    r = Referee(chess.Board())
    bad = occupancy(r.board)
    bad["e5"] = bad.pop("e2")
    r.submit(bad)
    assert r.submit(after(r.board, "e2e4")).kind == "legal"


def test_press_without_move_is_illegal_7_5_3():
    r = Referee(chess.Board())
    v = r.submit(occupancy(r.board))
    assert v.kind == "illegal" and v.article == "7.5.3"


def test_no_press_means_nothing_completed():
    r = Referee(chess.Board())
    v = r.submit(occupancy(r.board), pressed=False)
    assert v.kind == "no_move" and r.illegal[True] == 0


def test_moving_into_check_is_illegal():
    r = Referee(chess.Board("4k3/8/8/8/8/8/r7/4K3 w - - 0 1"))
    bad = occupancy(r.board)
    bad["e2"] = bad.pop("e1")              # the rook on a2 attacks e2
    assert r.submit(bad).kind == "illegal"


def test_pawn_left_on_last_rank_is_7_5_2():
    r = Referee(chess.Board("8/P6k/8/8/8/8/8/K7 w - - 0 1"))
    obs = occupancy(r.board)
    obs["a8"] = obs.pop("a7")
    v = r.submit(obs)
    assert v.kind == "illegal" and v.article == "7.5.2" and v.pawn_to_queen


def test_colour_only_observation_castling_and_promotion():
    r = Referee(chess.Board("r3k2r/8/8/8/8/8/8/R3K2R w KQkq - 0 1"))
    v = r.submit(after(r.board, "e1g1", letters=False))
    assert v.kind == "legal" and v.move.uci() == "e1g1"
    r = Referee(chess.Board("8/P6k/8/8/8/8/8/K7 w - - 0 1"))
    v = r.submit(after(r.board, "a7a8q", letters=False))
    assert v.kind == "legal" and v.move.promotion == chess.QUEEN


def test_castling_through_check_illegal():
    r = Referee(chess.Board("4k3/8/8/8/8/8/5r2/R3K2R w KQ - 0 1"))     # f2 rook attacks f1: O-O crosses an attacked square
    bad = occupancy(r.board)
    bad["g1"], bad["f1"] = bad.pop("e1"), bad.pop("h1")
    assert r.submit(bad).kind == "illegal"
