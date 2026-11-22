"""Debug: e2e4, e7e5 in the determinism test's world (extended arm, 40 mm squares, seed 5), with the chooser ('auto') and with the table; prints the pawn grasp heights and the failure."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import chess
from simtest.cases import Case
from simtest.runner import build
import ik_chess.motion as M
for mode in ("auto", "table"):
    case = Case(seed=5, arm="extended", square=0.040)
    w, mo, pl, b = build(case)
    sks = pl.skills if isinstance(pl.skills, (list, tuple)) else [pl.skills]
    if mode == "table":
        for sk in sks:
            sk.gh_override = {}
    sk = sks[-1]
    print(mode, "piece_set", w.L.piece_set, "scale", w.L.piece_scale, "override", {k: round(v*1000,1) for k, v in sk.gh_override.items()}, "mu", getattr(w, "jaw_mu", None), flush=True)
    for u in ("e2e4", "e7e5"):
        mv = chess.Move.from_uci(u)
        r = pl.play(b, mv); b.push(mv)
        print(mode, u, r.ok, r.phase, r.why, flush=True)
