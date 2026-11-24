"""print where the pieces of a saved game state really are: python dbg_where.py PREFIX name1 name2 ..."""
import sys, pickle, numpy as np, chess
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import default_square, layout_for
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.world import SimWorld
st = pickle.load(open(sys.argv[1] + ".state.pkl", "rb"))
L = layout_for(default_square("long"), "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
w = SimWorld(L, seed=7, arm="long", offset_frac=0.25, knight_tidy=True); w.reset_arms()
mos = [Skills(w, k) for k in range(2)]
pl = Player(w, mos, "oracle"); pl.reset(chess.Board()); pl.restore(st["ck"])
print("ply", st["ply"])
for n in sys.argv[2:]:
    p = w.pos(n); sq = L.square_of_xy(p[:2])
    print(n, np.round(p, 4), "tilt", round(w.tilt_deg(n), 1), "sq", sq, "centre", np.round(L.square_xy(sq), 4) if sq else None, "where", w.where.get(n))
print("truth f8", w.truth_squares().get("f8"), "g8", w.truth_squares().get("g8"), "h8", w.truth_squares().get("h8"), "e8", w.truth_squares().get("e8"))
print({k: v for k, v in pl.sq2name.items() if k[1] == "8"})
