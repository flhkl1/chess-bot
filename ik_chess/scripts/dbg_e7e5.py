"""Debug: e2e4, e7e5 in the determinism test's world (extended arm, seed 5) at several square sizes with the set that the world uses (real size since #156)."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import chess
from simtest.cases import Case
from simtest.runner import build
for sq in (0.040, 0.050, 0.057):
    case = Case(seed=5, arm="extended", square=sq)
    w, mo, pl, b = build(case)
    sks = pl.skills if isinstance(pl.skills, (list, tuple)) else [pl.skills]
    print("square", sq, "border", w.L.border, "set", w.L.piece_set, "scale", w.L.piece_scale, "override", {k: round(v*1000,1) for k, v in sks[-1].gh_override.items()}, flush=True)
    for u in ("e2e4", "e7e5"):
        mv = chess.Move.from_uci(u)
        r = pl.play(b, mv); b.push(mv)
        print("  ", u, r.ok, r.phase, r.why, flush=True)
