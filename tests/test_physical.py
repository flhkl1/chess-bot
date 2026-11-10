"""A chess move -> what the arm physically has to do."""

import sys
from pathlib import Path

sys.path[:0] = [str(Path(__file__).resolve().parents[1] / "src" / "game")]
from physical import physical_steps  # noqa: E402
from pychess import chess  # noqa: E402  (python-chess, not Kripner's package of the same name)


def steps(fen, uci):
    b = chess.Board(fen)
    return physical_steps(b, chess.Move.from_uci(uci))


def test_quiet_move():
    assert steps(chess.STARTING_FEN, "g1f3") == [("move", "knight", "g1", "f3")]


def test_capture_clears_the_target_first():
    fen = "rnbqkbnr/ppp1pppp/8/3p4/4P3/8/PPPP1PPP/RNBQKBNR w KQkq - 0 2"
    assert steps(fen, "e4d5") == [("capture", "pawn", "d5"), ("move", "pawn", "e4", "d5")]


def test_castling_moves_the_king_first():  # FIDE 4.4
    fen = "r3k2r/8/8/8/8/8/8/R3K2R w KQkq - 0 1"
    assert steps(fen, "e1g1") == [("move", "king", "e1", "g1"), ("move", "rook", "h1", "f1")]
    assert steps(fen.replace(" w ", " b "), "e8c8") == [("move", "king", "e8", "c8"), ("move", "rook", "a8", "d8")]


def test_en_passant_removes_the_passed_pawn():
    fen = "4k3/8/8/3pP3/8/8/8/4K3 w - d6 0 2"
    assert steps(fen, "e5d6") == [("capture", "pawn", "d5"), ("move", "pawn", "e5", "d6")]


def test_promotion_with_capture():
    fen = "1r2k3/P7/8/8/8/8/8/4K3 w - - 0 1"
    assert steps(fen, "a7b8q") == [("capture", "rook", "b8"), ("move", "pawn", "a7", "b8"),
                                   ("promote", "queen", "b8")]
