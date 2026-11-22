"""Castling error study (wrist + adjust, retries, long arm): python t_castle2.py SIDE COLOUR SEEDS(comma) [-v]
prints per run: ok, retries, err_king_mm, err_rook_mm, refinement of the rook pick (guess/est/true centre)."""
import sys
from pathlib import Path
import numpy as np, chess
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import geometry as G
from ik_chess.world import SimWorld
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.vision import Refiner
side, col = sys.argv[1], sys.argv[2]
seeds = [int(x) for x in sys.argv[3].split(",")]
b0 = chess.Board("r3k2r/pppppppp/8/8/8/8/PPPPPPPP/R3K2R " + col + " KQkq - 0 1")
mv = b0.parse_san(side)
L = G.layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
for sd in seeds:
    w = SimWorld(L, seed=sd, arm="long", offset_frac=0.25, knight_tidy=True); w.reset_arms()
    mos = [Skills(w, k, log=(print if "-v" in sys.argv else None)) for k in range(2)]
    pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=sd)); pl.adjust = True
    b = b0.copy(); pl.reset(b)
    r, nre = pl.play_with_retries(b, mv, 3)
    rook = {"w": "w_R_1" if side == "O-O" else "w_R_0", "b": "b_R_1" if side == "O-O" else "b_R_0"}[col]
    refl = [x for mo in mos for x in mo.refine_log if x["name"] == rook]
    rr = [(np.round((np.array(x["est"]) - np.array(x["guess"])) * 1000, 1).tolist(), round(x["score"], 2), x.get("applied")) for x in refl]
    print("PLACES", seed_ := sd, [x for mo in mos for x in mo.place_log], flush=True)
    print(f"RUN {side} {col} seed {sd}: ok={r.ok} retries={nre} {r.phase} err_king={r.err_king_mm:.1f} err_rook={r.err_rook_mm:.1f} adjusts={len(r.adjusts)} rook_refine(shift mm, score, applied)={rr}", flush=True)
