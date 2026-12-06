"""Debug: e2e4, e7e5 in the determinism test's world (extended arm, 40 mm, seed 5) with the pawn grasp height swept (mm)."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import chess
from simtest.cases import Case
from simtest.runner import build
for gh in (None, 12, 15, 18, 21):
    case = Case(seed=5, arm="extended", square=0.040)
    w, mo, pl, b = build(case)
    sks = pl.skills if isinstance(pl.skills, (list, tuple)) else [pl.skills]
    if gh:
        for sk in sks:
            sk.gh_override = {**sk.gh_override, "pawn": gh / 1000}
    print("pawn", gh, {k: round(v*1000,1) for k, v in sks[-1].gh_override.items()}, flush=True)
    for u in ("e2e4", "e7e5"):
        mv = chess.Move.from_uci(u)
        r = pl.play(b, mv); b.push(mv)
        print("  ", u, r.ok, r.phase, r.why, flush=True)
