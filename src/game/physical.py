"""A chess move -> what the arm physically has to do, in order.

  ("capture", piece, square)       take the piece off `square` into the bowl beside the board
  ("move", piece, from, to)        pick a piece up and put it down on another square
  ("promote", piece, square)       swap the pawn on `square` for `piece` (a person does this for now)

Captures come first so the target square is free. Castling moves the king first, then the rook (FIDE
Laws, 4.4). Kripner's chess robot composes the same way: scripted moves above the board, a learned
pick and place at each end, and an extra trip to a bowl for a capture.
"""

from pychess import chess


def name(piece_type):
    return chess.piece_name(piece_type)


def physical_steps(board, move):
    """board: the position BEFORE `move` (python-chess)."""
    sq = chess.square_name
    piece = board.piece_at(move.from_square)
    steps = []
    if board.is_en_passant(move):
        passed = move.to_square + (-8 if board.turn == chess.WHITE else 8)
        steps.append(("capture", "pawn", sq(passed)))
    elif board.is_capture(move):
        steps.append(("capture", name(board.piece_at(move.to_square).piece_type), sq(move.to_square)))
    if board.is_castling(move):
        rank = chess.square_rank(move.from_square)
        kingside = chess.square_file(move.to_square) == 6
        rook_from = chess.square(7 if kingside else 0, rank)
        rook_to = chess.square(5 if kingside else 3, rank)
        steps += [("move", "king", sq(move.from_square), sq(move.to_square)),
                  ("move", "rook", sq(rook_from), sq(rook_to))]
    else:
        steps.append(("move", name(piece.piece_type), sq(move.from_square), sq(move.to_square)))
    if move.promotion:
        steps.append(("promote", name(move.promotion), sq(move.to_square)))
    return steps
