"""Periodic board check test (long arm, wrist+adjust, oracle OFF): random 0-8 mm offsets on 6 pieces at the start position, scan with the overhead + diagonal
cameras, re-centre the flagged pieces with j'adoube, re-scan.  python t_boardscan.py [seed]"""
import sys
from pathlib import Path
import chess
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.vision import Refiner
from ik_chess.world import SimWorld
from ik_chess.boardscan import BoardScan
seed = int(sys.argv[1]) if len(sys.argv) > 1 else 3
L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
w = SimWorld(L, seed=seed, arm="long", offset_frac=0.05, knight_tidy=True)
w.reset_arms()
mos = [Skills(w, k) for k in range(2)]
pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=seed)); pl.adjust = True
b = chess.Board(); pl.reset(b)
pl.scan = BoardScan(w, seed=seed)
pl.scan_recentre = True                           # the test exercises the (opt-in) re-centring
rng = np.random.default_rng(seed)
knights = len(sys.argv) > 2 and sys.argv[2] == "knights"
names = [n for n in w.names if w.where.get(n, ("",))[0] == "sq" and (w.typ[n] == "N") == knights]
print("pieces under test:", "knights" if knights else "non-knights")
pick = list(rng.permutation(names))[:(4 if knights else 6)]
true0 = {}
for n in pick:
    mag, ang = rng.uniform(3, 8), rng.uniform(0, 2 * np.pi)
    sq = L.square_of_xy(w.pos(n)[:2])
    new = L.square_xy(sq) + mag / 1000 * np.array([np.cos(ang), np.sin(ang)])
    w.put(n, new, 0.0)
    true0[n] = (sq, mag)
before = w.snapshot()
pl.rk, pl.mo = 1, mos[1]; pl.events, pl.t_ply, pl.adjust_log, pl.ctx = [], 0.0, [], {}
import mujoco; mujoco.mj_forward(w.m, w.d)
flagged, est = pl.scan.flagged(b)
print("offset pieces:", {n: (sq, round(m, 1)) for n, (sq, m) in true0.items()})
allest = pl.scan.scan(b)
print("est at the offset squares:", {sq: (round(allest[sq]["magnitude_mm"], 1), round(allest[sq]["conf"], 2), bool(allest[sq]["off_centre"])) for n, (sq, m) in true0.items() if sq in allest})
true_all = {L.square_of_xy(w.pos(n)[:2]): float(np.linalg.norm(w.pos(n)[:2] - L.square_xy(L.square_of_xy(w.pos(n)[:2]))) * 1000) for n in w.names if L.square_of_xy(w.pos(n)[:2])}
print("true offsets over 3 mm (incl. the setup jitter):", {s: round(v, 1) for s, v in true_all.items() if v > 3})
print("flagged:", [(sq, round(e["magnitude_mm"], 1), round(e["conf"], 2)) for sq, e in flagged])
pl.rk, pl.mo = 1, mos[1]
pl.start_of_turn_check(b)
mos[1].go_home()
after = {n: round(float(np.linalg.norm(w.pos(n)[:2] - L.square_xy(L.square_of_xy(w.pos(n)[:2]))) * 1000), 1) for n in pick}
print("log:", pl.scan_log)
print("adjust_log:", [{k: (round(v, 2) if isinstance(v, float) else v) for k, v in r.items()} for r in pl.adjust_log])
print("true offset squares:", {L.square_of_xy(w.pos(n)[:2]) if False else sq: round(m, 1) for n, (sq, m) in true0.items()})
print("offsets after (mm):", after)
print("knocked:", w.knocked(before, set(pick)))
print("worst offset after, offset pieces only (mm):", max(after.values()), "| pieces within 2 mm:", sum(1 for v in after.values() if v <= 2.0), "of", len(after))
print("rescan flagged:", [(sq, round(e["magnitude_mm"], 1)) for sq, e in pl.scan.flagged(b)[0]])
