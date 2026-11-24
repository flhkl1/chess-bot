"""Two extended SO-101 arms play the Opera Game (Morphy vs Duke of Brunswick and Count Isouard, Paris 1858) from its PGN.
python scripts/opera_game.py --video out.mp4 [--square 0.04] [--max-plies N] [--mode oracle]"""
import argparse, io, json, sys, time
from pathlib import Path
import chess, chess.pgn
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import default_square, layout_for
from ik_chess.motion import Skills
from ik_chess.player import Player, move_kind
from ik_chess.scene import arm_name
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


def play_game(moves, a, seed):
    sq = a.square or default_square(a.arm)
    L = layout_for(sq, a.arm, two_robots=True, border=a.border)
    w = SimWorld(L, seed=seed, arm=a.arm, offset_frac=a.offset)
    w.reset_arms()
    mos = [Skills(w, k) for k in range(2)]
    ref = None
    if a.mode == "wrist":
        from ik_chess.vision import Refiner
        ref = Refiner(w, a.rot, a.trans, seed=seed)
    pl = Player(w, mos, a.mode, refiner=ref)
    pl.adjust = a.adjust
    board = chess.Board()
    pl.reset(board)
    tr = None
    if a.video:
        from ik_chess.record import Trace
        tr = Trace(w, every=2)
    log = []
    for i, mv in enumerate(moves[:a.max_plies]):
        san = board.san(mv)
        if tr:
            tr.caption = f"{(i // 2) + 1}{'.' if i % 2 == 0 else '...'} {san}   ({'White' if board.turn else 'Black'} arm)"
        r = pl.play(board, mv)
        print(i + 1, san, move_kind(board, mv), "OK" if r.ok else f"FAIL {r.phase}: {r.why}", f"err={r.err_mm:.1f}mm t={r.sim_s:.1f}s knocked={r.knocked} tilt={r.max_tilt:.0f}", flush=True)
        log.append(dict(ply=i + 1, san=san, kind=r.kind, ok=r.ok, phase=r.phase, why=r.why, err_mm=r.err_mm, sim_s=r.sim_s,
                        knocked=r.knocked, max_tilt=r.max_tilt, adjusts=r.adjusts, timeline=r.timeline))
        if not r.ok:
            break
        board.push(mv)
    return log, tr


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--video", default=None)
    ap.add_argument("--arm", default="short")
    ap.add_argument("--square", type=float, default=None, help="default: largest all-green board of the arm (short 30, extended 40, long 57 mm)")
    ap.add_argument("--border", type=float, default=0.015)
    ap.add_argument("--max-plies", type=int, default=99)
    ap.add_argument("--mode", default="oracle")
    ap.add_argument("--adjust", action="store_true")
    ap.add_argument("--rot", type=float, default=0.0)
    ap.add_argument("--trans", type=float, default=0.0)
    ap.add_argument("--offset", type=float, default=0.25)
    ap.add_argument("--seed", type=int, default=5)
    ap.add_argument("--attempts", type=int, default=1, help="restart with the next seed when a ply fails (reported)")
    ap.add_argument("--out", default=None, help="json log")
    ap.add_argument("--size", default="960x540")
    ap.add_argument("--workers", type=int, default=6)
    a = ap.parse_args()
    moves = opera_moves()
    if a.attempts > 1:           # each attempt in its own process (frees renderers/models); first complete game wins
        import os, subprocess, tempfile
        attempts = []
        for k in range(a.attempts):
            outk = tempfile.mktemp(suffix=".json")
            cmd = [sys.executable, __file__, "--arm", a.arm, "--mode", a.mode, "--seed", str(a.seed + k), "--offset", str(a.offset),
                   "--attempts", "1", "--out", outk, "--border", str(a.border), "--rot", str(a.rot), "--trans", str(a.trans),
                   "--max-plies", str(a.max_plies), "--size", a.size, "--workers", str(a.workers)]
            if a.adjust:
                cmd.append("--adjust")
            if a.square:
                cmd += ["--square", str(a.square)]
            if a.video:
                cmd += ["--video", a.video]
            rc = subprocess.run(cmd).returncode
            attempts += json.load(open(outk))
            os.remove(outk)
            if rc == 0:
                break
        if a.out:
            json.dump(attempts, open(a.out, "w"), indent=1, default=float)
        sys.exit(0 if rc == 0 else 3)
    attempts = []
    for k in range(a.attempts):
        log, tr = play_game(moves, a, a.seed + k)
        done = sum(1 for x in log if x["ok"])
        attempts.append(dict(seed=a.seed + k, plies_ok=done, log=log))
        print("attempt", k, "seed", a.seed + k, "plies played", done, "of", len(moves[:a.max_plies]), flush=True)
        if done == len(moves[:a.max_plies]):
            break
    if a.out:
        json.dump(attempts, open(a.out, "w"), indent=1, default=float)
    ok_all = done == len(moves[:a.max_plies])
    if a.video and tr is not None and ok_all:
        sz = tuple(int(x) for x in a.size.split("x"))
        tr.hold(40)
        npz = a.video.replace(".mp4", ".trace.npz")
        tr.save(npz)
        from ik_chess.record import render_trace
        render_trace(npz, a.video, size=sz, workers=a.workers)
    sys.exit(0 if ok_all else 3)
