# ruff: noqa
"""Read the on-screen 2D board of a stream into chains of legal positions (the 'livestream idea'), to be used instead of a PGN by align.py.
  python overlay_chain.py --reads reads.jsonl --roi x0,y0,x1,y1 --out chains.json [--minrun 2 --maxply 3]
1. per frame: the refined candidate whose centre is in the ROI (the overlay). 2. orientation k (which quad corner is a1): the k whose reads are most often a PLAUSIBLE position
(one K, one k, <=8 pawns each, no pawn on rank 1/8, <=16 pieces each; 4 rotations of a real overlay: only the right one is plausible). 3. runs of identical positions (>= minrun
frames) are stable positions; consecutive stable positions must be joined by <= maxply LEGAL plies (BFS over python-chess moves comparing the piece placement); a position that can
not be joined starts a new chain. Single-frame misreads are dropped by the run rule. A chain is a pseudo game {name, fen[], pos[]} for align.py (--chains)."""
import argparse, json, sys
from collections import Counter
import chess
import numpy as np

sys.path.insert(0, "src/pieces/harvest")
from align import pos_labels, CH

SYM = "PNBRQKpnbrqk"


def board_from_read(r):
    b = chess.Board(None)
    for sq, c in enumerate(r):
        if c:
            b.set_piece_at(sq, chess.Piece.from_symbol(SYM[c - 1]))
    return b


def plausible(r):
    r = np.asarray(r)
    if (r == 6).sum() != 1 or (r == 12).sum() != 1:
        return False
    if (r == 1).sum() > 8 or (r == 7).sum() > 8 or (r > 0).sum() > 32 or ((r >= 1) & (r <= 6)).sum() > 16 or (r >= 7).sum() > 16:
        return False
    for sq in list(range(8)) + list(range(56, 64)):
        if r[sq] in (1, 7):
            return False
    return True


def link(a_fen, b_fen, maxply):
    """True if placement b is reachable from a by <= maxply legal plies (either side to move first)."""
    if a_fen == b_fen:
        return 0
    for turn in ("w", "b"):
        try:
            b0 = chess.Board(a_fen + f" {turn} KQkq - 0 1")
        except ValueError:
            continue
        frontier = [b0]
        for d in range(1, maxply + 1):
            nxt = []
            for bd in frontier:
                for m in bd.legal_moves:
                    bd.push(m)
                    if bd.board_fen() == b_fen:
                        return d
                    nxt.append(bd.copy(stack=False))
                    bd.pop()
            frontier = nxt
            if len(frontier) > 60000:
                break
    return None


def centre_in(q, roi):
    c = np.mean(q, 0)
    return roi[0] <= c[0] <= roi[2] and roi[1] <= c[1] <= roi[3]


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--reads", required=True); ap.add_argument("--roi", required=True); ap.add_argument("--out", required=True)
    ap.add_argument("--minrun", type=int, default=2); ap.add_argument("--maxply", type=int, default=3)
    a = ap.parse_args(); roi = [float(x) for x in a.roi.split(",")]
    frames = sorted((json.loads(l) for l in open(a.reads)), key=lambda r: r["id"])
    ov = []
    for fr in frames:
        cs = [c for c in fr["cands"] if centre_in(c["quad"], roi)]
        ov.append(max(cs, key=lambda c: c["inliers"]) if cs else None)
    have = [c for c in ov if c]
    sc = [sum(plausible(c["reads"][k]) for c in have) / max(len(have), 1) for k in range(4)]
    k = int(np.argmax(sc))
    print("overlay frames", len(have), "of", len(frames), "plausible fraction per rotation", [round(s, 2) for s in sc], file=sys.stderr)
    if sc[k] < 0.6:
        sys.exit("overlay orientation not determined")
    seq = []  # (frame index, fen)
    for i, c in enumerate(ov):
        if c and plausible(c["reads"][k]):
            seq.append((i, board_from_read(c["reads"][k]).board_fen()))
    runs = []  # (fen, first, last, n)
    for i, f in seq:
        if runs and runs[-1][0] == f and i - runs[-1][2] <= 6:
            runs[-1][2] = i; runs[-1][3] += 1
        else:
            runs.append([f, i, i, 1])
    # a position seen in fewer than minrun frames is a transient misread unless it is the same as the next run
    stable = [r for r in runs if r[3] >= a.minrun]
    chains, cur = [], []
    for r in stable:
        if not cur:
            cur = [r[0]]; continue
        if r[0] == cur[-1]:
            continue
        d = link(cur[-1], r[0], a.maxply)
        if d is None:
            chains.append(cur); cur = [r[0]]
        else:
            cur.append(r[0])
    if cur:
        chains.append(cur)
    out = []
    for n, ch in enumerate(chains):
        if len(ch) < 3:
            continue
        out.append({"name": f"overlay chain {n}", "fen": ch, "pos": [pos_labels(chess.Board(f + " w - - 0 1")).tolist() for f in ch]})
    print("stable positions", len(stable), "chains (>=3 positions):", [len(c["fen"]) for c in out], file=sys.stderr)
    json.dump({"k": k, "plausible": sc, "chains": out}, open(a.out, "w"))
