"""e2e4 at border 0.015 (tests/test_clock_press_sweep.py setup): the pawn drag after the release, with per-tick release/retreat diagnostics (IK_RELEASE_DIAG=1 IK_RETREAT_DIAG=1)."""
import sys
from pathlib import Path
import chess
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.vision import Refiner
from ik_chess.world import SimWorld
L = layout_for(0.057, "long", two_robots=True, border=0.015, piece_set="dgt_plastic_95")
w = SimWorld(L, seed=4, arm="long", offset_frac=0.05, knight_tidy=True); w.reset_arms()
mos = [Skills(w, k, log=print) for k in range(2)]
pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=4)); pl.adjust = True
b = chess.Board(); pl.reset(b)
r = pl.play(b, chess.Move.from_uci("e2e4"))
print("RESULT", r.ok, r.phase, r.why, "touches", r.touches, "drag", r.drag, "err", r.err_mm)
print("PLACE_LOG", [x for m in mos for x in m.place_log])
