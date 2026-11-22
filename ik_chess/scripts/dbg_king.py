"""Debug test_king_e2's world (polyhaven_staunton, long arm, 57 mm, seed 7): e2e4 and e7e5 with the pawn grasp height swept (mm); also the PIECE_SETS pawn height."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import chess
from ik_chess.geometry import layout_for, PIECE_SETS
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.vision import Refiner
from ik_chess.world import SimWorld
print("polyhaven pawn h mm", PIECE_SETS["polyhaven_staunton"]["pawn"]["h"] * 1000, flush=True)
for gh in (None, 14, 17, 20, 23, 26):
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=7, arm="long", offset_frac=0.1, knight_tidy=True); w.reset_arms()
    mos = [Skills(w, k) for k in range(2)]
    if gh:
        for m_ in mos: m_.gh_override = {**m_.gh_override, "pawn": gh / 1000}
    print("pawn", gh, {k: round(v * 1000, 1) for k, v in mos[1].gh_override.items()}, flush=True)
    pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=7)); pl.adjust = True
    b = chess.Board(); pl.reset(b)
    for uci in ("e2e4", "e7e5"):
        mv = chess.Move.from_uci(uci); pl.touch, pl.handled = {}, set()
        r = pl.play(b, mv); b.push(mv)
        print("  ", uci, r.ok, r.phase, r.why, flush=True)
        if not r.ok: break
