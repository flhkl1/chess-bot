"""Hold-pose error per piece type: for each type play one move from a sparse FEN with the oracle OFF and print the believed-vs-true in-jaw offsets
(axial = along the jaw axis, trans = along the pad, z, tilt) of the nominal-radius estimate and of the measured-gap estimate.
python hold_probe.py SEED   (IK_HOLD_GAP=1 uses the gap estimate for the placement)"""
import os, sys, json
from pathlib import Path
import chess, numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.vision import Refiner
from ik_chess.world import SimWorld
seed = int(sys.argv[1])
CASES = [("pawn", "4k3/8/8/8/8/8/4P3/4K3 w - - 0 1", "e2e4"), ("knight", "4k3/8/8/8/8/8/8/1N2K3 w - - 0 1", "b1c3"), ("bishop", "4k3/8/8/8/8/8/8/2B1K3 w - - 0 1", "c1f4"),
         ("rook", "4k3/8/8/8/8/8/8/R3K3 w - - 0 1", "a1a4"), ("queen", "4k3/8/8/8/8/8/8/3QK3 w - - 0 1", "d1d4"), ("king", "4k3/8/8/8/8/8/8/4K3 w - - 0 1", "e1e2")]
for typ, fen, mv in CASES:
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=seed, arm="long", offset_frac=0.1, knight_tidy=True)
    w.reset_arms()
    mos = [Skills(w, k, log=(print if os.environ.get("IK_VERBOSE") else None)) for k in range(2)]
    pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=seed))
    pl.adjust = False
    b = chess.Board(fen)
    pl.reset(b)
    pl.touch, pl.handled = {}, set()
    r = pl.play(b, chess.Move.from_uci(mv))
    hl = [h for m_ in mos for h in m_.hold_log]
    print("HOLD", json.dumps(dict(seed=seed, typ=typ, move=mv, ok=r.ok, why=r.why, err_mm=round(float(r.err_mm), 1), sha=os.environ.get("IK_SHA", "?"), hold_gap=os.environ.get("IK_HOLD_GAP", "0"), hold=hl)), flush=True)
    del pl, mos, w
    import gc; gc.collect()
