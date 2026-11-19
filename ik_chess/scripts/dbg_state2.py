"""Rebuild the AlphaZero game world at the saved state and run pick(square) verbosely: python dbg_state2.py PREFIX SQUARE"""
import sys, pickle, numpy as np, chess
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import default_square, layout_for
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.vision import Refiner
from ik_chess.world import SimWorld
prefix, sqn = sys.argv[1], sys.argv[2]
st = pickle.load(open(prefix + ".state.pkl", "rb"))
L = layout_for(default_square("long"), "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
w = SimWorld(L, seed=7, arm="long", offset_frac=0.10, knight_tidy=True); w.reset_arms()
mos = [Skills(w, k, log=print) for k in range(2)]
pl = Player(w, mos, "wrist", refiner=Refiner(w, 0, 0, seed=7)); pl.adjust = True; pl.reset(chess.Board()); pl.restore(st["ck"])
k = 1 if int(sqn[1]) <= 4 else 0
mo = mos[k]; nm = pl.sq2name[sqn]
print("piece", nm, np.round(w.pos(nm), 3), "ply", st["ply"])
try:
    mo.pick(nm, L.square_xy(sqn))
except Exception as e:
    print("FAIL", e)
