"""Replay ONE ply of the game from a saved state with verbose planning: python dbg_ply.py PREFIX"""
import sys, pickle, numpy as np, chess, chess.pgn
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import default_square, layout_for
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.vision import Refiner
from ik_chess.world import SimWorld
st = pickle.load(open(sys.argv[1] + ".state.pkl", "rb"))
g = chess.pgn.read_game(open(Path(__file__).resolve().parents[1] / "games/alphazero_stockfish8_2017_immortal_zugzwang.pgn")); mv = list(g.mainline_moves())
L = layout_for(default_square("long"), "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
w = SimWorld(L, seed=7, arm="long", offset_frac=0.10, knight_tidy=True); w.reset_arms()
mos = [Skills(w, k, log=(print if "-v" in sys.argv else None)) for k in range(2)]
for _m in mos:
    _m.log_ik = '-v' in sys.argv
pl = Player(w, mos, "wrist", refiner=Refiner(w, 0, 0, seed=7)); pl.adjust = True; pl.reset(chess.Board()); pl.restore(st["ck"])
b = chess.Board()
for m in mv[:st["ply"]]: b.push(m)
m = mv[st["ply"]]; print("ply", st["ply"] + 1, b.san(m))
r = pl.play(b, m); print(r.ok, r.phase, r.why, r.err_mm, r.knocked)
