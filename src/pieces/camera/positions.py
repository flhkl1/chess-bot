"""Sample real-game positions (lichess PGNs), stratified toward dense boards. Output: list of dict(fen, pieces=[(ch,f,r)])."""
import json
import sys

import chess
import chess.pgn
import numpy as np

PGN = "/home/andrew/berkeley/cs180/final_project/chess-bot-pieces/data/pieces/pgn/games.pgn"


def sample(n=300, seed=0, max_games=6000):
    rng = np.random.default_rng(seed)
    bins = {"dense": [], "mid": [], "sparse": []}
    want = {"dense": int(0.4 * n), "mid": int(0.4 * n), "sparse": n - 2 * int(0.4 * n)}
    with open(PGN) as fh:
        for g in range(max_games):
            game = chess.pgn.read_game(fh)
            if game is None:
                break
            moves = list(game.mainline_moves())
            if len(moves) < 12:
                continue
            b = game.board()
            ply = int(rng.integers(6, len(moves)))
            for m in moves[:ply]:
                b.push(m)
            k = len(b.piece_map())
            name = "dense" if k >= 26 else "mid" if k >= 14 else "sparse"
            if len(bins[name]) < want[name]:
                bins[name].append(b.fen())
            if all(len(bins[k_]) >= want[k_] for k_ in bins):
                break
    out = []
    for name, fens in bins.items():
        for fen in fens:
            b = chess.Board(fen)
            out.append(dict(fen=fen, bin=name, pieces=[(p.symbol(), chess.square_file(s), chess.square_rank(s)) for s, p in b.piece_map().items()]))
    return out


if __name__ == "__main__":
    P = sample()
    json.dump(P, open(sys.argv[1], "w"))
    print(len(P), {b: sum(p["bin"] == b for p in P) for b in ("dense", "mid", "sparse")}, np.mean([len(p["pieces"]) for p in P]))
