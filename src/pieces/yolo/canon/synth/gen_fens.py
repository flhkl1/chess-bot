"""Board positions for the synthetic renders: one FEN piece-placement field per line.

  python gen_fens.py OUT.txt [N=20000] [SEED=0]

40% come from random legal play (python-chess), stopped at a random ply, so piece counts and usual squares look like games.
35% are free placements: 2 to 32 pieces drawn from the stock of one set, on random squares, so every type is seen on every square.
25% are sparse: 1 to 6 pieces on random squares, kings not required (a robot's table often holds a few pieces; in game positions a lone
tall piece is always a king, which a model learns as a rule).
"""
import random
import sys

import chess

STOCK = "P" * 8 + "NNBBRRQK"


def from_play(rnd):
    b = chess.Board()
    for _ in range(int(rnd.triangular(0, 140, 30))):
        moves = list(b.legal_moves)
        if not moves:
            break
        b.push(rnd.choice(moves))
    return b.board_fen()


def free(rnd, lo=2, hi=32):
    stock = list(STOCK) + list(STOCK.lower())
    if rnd.random() < 0.15:
        stock += ["Q", "q"]
    if hi <= 6:  # sparse: every type equally likely, so the big pieces are seen alone as often as pawns
        stock = [t if rnd.random() < 0.5 else t.lower() for t in (rnd.choice("PNBRQK") for _ in range(hi))]
    pcs = rnd.sample(stock, rnd.randint(lo, min(hi, len(stock))))
    sq = rnd.sample(range(64), len(pcs))
    grid = [None] * 64
    for s, p in zip(sq, pcs):
        grid[s] = p
    rows = []
    for r in range(7, -1, -1):
        row, gap = "", 0
        for f in range(8):
            p = grid[r * 8 + f]
            if p is None:
                gap += 1
            else:
                row += (str(gap) if gap else "") + p
                gap = 0
        rows.append(row + (str(gap) if gap else ""))
    return "/".join(rows)


if __name__ == "__main__":
    out = sys.argv[1]
    n = int(sys.argv[2]) if len(sys.argv) > 2 else 20000
    rnd = random.Random(int(sys.argv[3]) if len(sys.argv) > 3 else 0)
    with open(out, "w") as fh:
        for k in range(n):
            u = rnd.random()
            fh.write((from_play(rnd) if u < 0.40 else free(rnd) if u < 0.75 else free(rnd, 1, 6)) + "\n")
    print("wrote", n, "positions to", out)
