"""Run the canonical move-type probes (one trial each) on the given arm/square; prints a line per move.
python t_all.py [names...]   env: IK_ARM IK_SQ IK_SEED IK_MODE"""
import os, sys, json
from pathlib import Path
import numpy as np, chess
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.world import SimWorld
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.geometry import layout_for
CASES = {
 "normal":   ("rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR b KQkq - 0 1", "e7e5"),
 "capture":  ("rnbqkbnr/ppp1pppp/8/3p4/4P3/8/PPPP1PPP/RNBQKBNR b KQkq - 0 2", "d5e4"),
 "castle_k": ("r1bqk2r/pppp1ppp/2n2n2/2b1p3/2B1P3/5N2/PPPP1PPP/RNBQ1RK1 b kq - 5 4", "e8g8"),
 "castle_q": ("r3kbnr/ppp1pppp/2nq4/3p1b2/3P1B2/2NQ4/PPP1PPPP/R3KBNR b KQkq - 0 1", "e8c8"),
 "ep":       ("rnbqkbnr/ppp1pppp/8/8/3pP3/8/PPPP1PPP/RNBQKBNR b KQkq e3 0 3", "d4e3"),
 "promo":    ("4k3/8/8/8/8/8/p5K1/8 b - - 0 1", "a2a1q"),
 "promo_cap":("4k3/8/8/8/8/8/p5K1/1R6 b - - 0 1", "a2b1q"),
 "knight":   ("rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR b KQkq e3 0 1", "g8f6"),
 "knight_cap": ("rnbqkb1r/pppppppp/5n2/8/3P4/2N5/PPP1PPPP/R1BQKBNR b KQkq - 0 1", "f6e4"),
 "w_normal": ("rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR w KQkq - 0 1", "e2e4"),
 "w_castle_q": ("r3k2r/pppqbppp/2n1bn2/3pp3/3PP3/2N1BN2/PPPQBPPP/R3K2R w KQkq - 0 1", "e1c1"),
}
names = sys.argv[1:] or list(CASES)
ARM = os.environ.get('IK_ARM', 'extended'); SQ = float(os.environ.get('IK_SQ', '0.040'))
for nm in names:
    fen, uci = CASES[nm]
    b = chess.Board(fen); mv = chess.Move.from_uci(uci)
    assert mv in b.legal_moves, (nm, 'illegal test move')
    L = layout_for(SQ, ARM, robot_white=b.turn, **({'piece_set': os.environ['IK_SET']} if os.environ.get('IK_SET') else {}), **({'near_gap': float(os.environ['IK_GAP'])} if os.environ.get('IK_GAP') else {}))
    w = SimWorld(L, seed=int(os.environ.get('IK_SEED', 3)), arm=ARM, knight_tidy=bool(os.environ.get('IK_TIDY')))
    w.reset_arms()
    mo = Skills(w); mode = os.environ.get("IK_MODE", "oracle")
    ref = None
    if mode == "wrist" or os.environ.get("IK_ADJUST"):
        from ik_chess.vision import Refiner
        ref = Refiner(w, float(os.environ.get("IK_ROT", 0)), float(os.environ.get("IK_TRANS", 0)))
    p = Player(w, mo, mode, refiner=ref); p.adjust = bool(os.environ.get("IK_ADJUST")); p.reset(b)
    r = p.play(b, mv)
    print(f"{nm:10s} {'OK ' if r.ok else 'FAIL'} {r.phase:14s} {r.why[:70]:70s} err={r.err_mm:5.1f}mm t={r.sim_s:5.1f}s wall={r.wall_s:4.0f}s knocked={r.knocked} tilt={r.max_tilt:.0f} adj={[(a['sq'], round(a['before_mm'],1), a.get('after_mm')) for a in r.adjusts]}", flush=True)
