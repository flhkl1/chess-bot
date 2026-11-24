"""Castling probe on the long arm (57 mm board, 2 robots): python t_castle.py KING_HEIGHT_MM [O-O|O-O-O] [w|b] [-v]  (0 = default scale)"""
import sys
from pathlib import Path
import chess
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import geometry as G
from ik_chess.world import SimWorld
from ik_chess.motion import Skills
from ik_chess.player import Player
kh = float(sys.argv[1]); side = sys.argv[2] if len(sys.argv) > 2 and not sys.argv[2].startswith("-") else "O-O"
col = sys.argv[3] if len(sys.argv) > 3 and not sys.argv[3].startswith("-") else "w"
ps = "polyhaven_staunton"
if kh > 0:
    G.SET_KING_HEIGHT[ps] = kh / 1000
fen = "r3k2r/pppppppp/8/8/8/8/PPPPPPPP/R3K2R " + col + " KQkq - 0 1"
b = chess.Board(fen)
mv = b.parse_san(side)
L = G.layout_for(0.057, "long", two_robots=True, border=0.025, piece_set=ps)
print("king mm", G.PIECE_SETS[ps]["king"]["h"] * L.piece_scale * 1000, "scale", L.piece_scale, flush=True)
w = SimWorld(L, seed=3, arm="long", offset_frac=0.10, knight_tidy=True); w.reset_arms()
mos = [Skills(w, k, log=(print if "-v" in sys.argv else None)) for k in range(2)]
pl = Player(w, mos, "oracle"); pl.reset(b)
r = pl.play(b, mv)
print("RESULT", side, col, "king", kh, r.ok, r.phase, r.why, f"err {r.err_mm:.1f} mm knocked {r.knocked}", flush=True)
