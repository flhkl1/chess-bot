"""The eight boards of the visualisation: name, FEN and the move the arm plays (None = static board)."""
import chess, random

def playout(seed, plies):
    rnd = random.Random(seed); b = chess.Board()
    for _ in range(plies):
        mv = rnd.choice([m for m in b.legal_moves if not b.is_capture(m)] or list(b.legal_moves)); b.push(mv)
    return b.fen()

BOARDS = [
    ("b0", chess.STARTING_FEN, "e2e4"),
    ("b1", "r1bqkbnr/pppp1ppp/2n5/4p3/2B1P3/5N2/PPPP1PPP/RNBQK2R b KQkq - 3 3", "g8f6"),
    ("b2", "rnbqkbnr/ppp1pppp/8/3p4/4P3/8/PPPP1PPP/RNBQKBNR w KQkq - 0 2", "e4d5"),
    ("b3", "r1bqk2r/pppp1ppp/2n2n2/2b1p3/2B1P3/5N2/PPPP1PPP/RNBQ1RK1 b kq - 5 4", "e8g8"),
    ("b4", playout(4, 18), None), ("b5", playout(5, 22), None), ("b6", playout(6, 14), None), ("b7", playout(7, 26), None),
]
if __name__ == "__main__":
    import sys
    for n, f, m in BOARDS: print(n, f, m or "")
