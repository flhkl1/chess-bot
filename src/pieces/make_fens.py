# ruff: noqa: E741, SIM115, B007, B905, F841
"""Sample board positions (FEN piece-placement field) from real game PGNs (lichess, CC0) for the renderer.

  python src/pieces/make_fens.py --pgn data/pieces/pgn/games.pgn --out data/pieces/fens.txt --n 30000
Mix: ~90% real mid-game positions (uniform over plies), 4% the start position, 6% random scatter of pieces.
"""

import argparse
import random

import chess
import chess.pgn


def scatter(rng):
    b = chess.Board(None)
    sqs = rng.sample(range(64), rng.randint(2, 32))
    kings = rng.sample(sqs, 2)
    b.set_piece_at(kings[0], chess.Piece(chess.KING, True))
    b.set_piece_at(kings[1], chess.Piece(chess.KING, False))
    for s in sqs:
        if s not in kings:
            pt = rng.choice([1, 2, 3, 4, 5, 6])
            b.set_piece_at(s, chess.Piece(pt, rng.random() < 0.5))
    return b.board_fen()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pgn", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--n", type=int, default=30000)
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    rng = random.Random(a.seed)
    fens = []
    with open(a.pgn) as f:
        while len(fens) < a.n:
            g = chess.pgn.read_game(f)
            if g is None:
                break
            moves = list(g.mainline_moves())
            if len(moves) < 10 or rng.random() < 0.5:
                continue
            b = g.board()
            k = rng.randint(0, len(moves))
            for m in moves[:k]:
                b.push(m)
            fens.append(b.board_fen())
            if rng.random() < 0.04:
                fens.append(chess.STARTING_BOARD_FEN)
            if rng.random() < 0.06:
                fens.append(scatter(rng))
    rng.shuffle(fens)
    open(a.out, "w").write("\n".join(fens) + "\n")
    print(len(fens), "positions")


if __name__ == "__main__":
    main()
