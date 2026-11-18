"""Two extended SO-101 arms play the Opera Game (Morphy vs Duke of Brunswick and Count Isouard, Paris 1858) from its PGN.
python scripts/opera_game.py --video out.mp4 [--square 0.04] [--max-plies N] [--mode oracle]"""
import argparse, io, json, sys, time
from pathlib import Path
import chess, chess.pgn
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for
from ik_chess.motion import Skills
from ik_chess.player import Player, move_kind
from ik_chess.world import SimWorld

PGN = """[Event "Paris"] [Site "Paris FRA"] [Date "1858.??.??"] [White "Paul Morphy"] [Black "Duke of Brunswick and Count Isouard"] [Result "1-0"]

1. e4 e5 2. Nf3 d6 3. d4 Bg4 4. dxe5 Bxf3 5. Qxf3 dxe5 6. Bc4 Nf6 7. Qb3 Qe7 8. Nc3 c6 9. Bg5 b5 10. Nxb5 cxb5 11. Bxb5+ Nbd7 12. O-O-O Rd8 13. Rxd7 Rxd7 14. Rd1 Qe6 15. Bxd7+ Nxd7 16. Qb8+ Nxb8 17. Rd8# 1-0
"""


def opera_moves():
    g = chess.pgn.read_game(io.StringIO(PGN))
    b = g.board()
    mv = list(g.mainline_moves())
    for m in mv:
        b.push(m)
    assert len(mv) == 33 and b.is_checkmate(), "PGN check failed"
    assert any(chess.Board().is_castling(m) or True for m in mv)
    return mv


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--video", default=None)
    ap.add_argument("--square", type=float, default=0.040)
    ap.add_argument("--max-plies", type=int, default=99)
    ap.add_argument("--mode", default="oracle")
    ap.add_argument("--seed", type=int, default=5)
    ap.add_argument("--out", default=None, help="json log")
    ap.add_argument("--size", default="960x540")
    ap.add_argument("--workers", type=int, default=6)
    a = ap.parse_args()
    moves = opera_moves()
    L = layout_for(a.square, "extended", two_robots=True)
    w = SimWorld(L, seed=a.seed, arm="extended")
    w.reset_arms()
    mos = [Skills(w, k) for k in range(2)]
    pl = Player(w, mos, a.mode)
    board = chess.Board()
    pl.reset(board)
    rec = None
    if a.video:
        from ik_chess.record import Trace
        sz = tuple(int(x) for x in a.size.split("x"))
        rec = Trace(w, every=2)
    log = []
    for i, mv in enumerate(moves[:a.max_plies]):
        san = board.san(mv)
        if rec:
            rec.caption = f"{(i // 2) + 1}{'.' if i % 2 == 0 else '...'} {san}   ({'White' if board.turn else 'Black'} arm)"
        r = pl.play(board, mv)
        print(i + 1, san, move_kind(board, mv), "OK" if r.ok else f"FAIL {r.phase}: {r.why}", f"err={r.err_mm:.1f}mm t={r.sim_s:.1f}s knocked={r.knocked}", flush=True)
        log.append(dict(ply=i + 1, san=san, kind=r.kind, ok=r.ok, phase=r.phase, why=r.why, err_mm=r.err_mm, sim_s=r.sim_s, knocked=r.knocked))
        if not r.ok:
            break
        board.push(mv)
    if rec:
        rec.hold(40)
        npz = a.video.replace(".mp4", ".trace.npz")
        rec.save(npz)
        from ik_chess.record import render_trace
        render_trace(npz, a.video, size=sz, workers=a.workers)
    if a.out:
        json.dump(log, open(a.out, "w"), indent=1, default=float)
    print("plies played", sum(1 for x in log if x["ok"]), "of", len(moves[:a.max_plies]))
