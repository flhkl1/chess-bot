"""Debug test_put_down: the adjust log and grasp heights after the forced re-centring failure."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import chess, numpy as np
from ik_chess.geometry import layout_for
from ik_chess.motion import Fail, Skills
from ik_chess.player import Player
from ik_chess.vision import Refiner
from ik_chess.world import SimWorld
for mode in ("pawn14", "pawn17", "pawn20", "pawn23", "pawn26"):
    L = layout_for(0.057, "long", two_robots=True, border=0.025)
    w = SimWorld(L, seed=3, arm="long", offset_frac=0.10, knight_tidy=True); w.reset_arms()
    mos = [Skills(w, k) for k in range(2)]
    if mode == "table":
        for m_ in mos: m_.gh_override = {}
    if mode.startswith("pawn"):
        for m_ in mos: m_.gh_override = {**m_.gh_override, "pawn": int(mode[4:]) / 1000}
    print(mode, "override", {k: round(v*1000,1) for k, v in mos[1].gh_override.items()}, flush=True)
    pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=3)); pl.adjust = True
    b = chess.Board(); pl.reset(b); pl.rk, pl.mo = 1, mos[1]; pl.events, pl.t_ply, pl.adjust_log = [], 0.0, []
    name = pl.sq2name["e2"]; p0 = w.pos(name); w.put(name, p0[:2] + np.array([0.012, 0.0]), 0.0)
    def fp(*a, **k): raise Fail("plan_place", "forced failure")
    mos[1].place = fp
    pl.maybe_adjust(name, "e2", force=True)
    print("  adjust_log", pl.adjust_log, flush=True)
