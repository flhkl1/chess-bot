"""#112 knock diagnosis: the t_boardscan scenario (6 non-knights displaced 3-8 mm at the start position, re-centring ON) with every re-centring split into phases
(pick | place | retreat); after each phase report which NON-target pieces moved more than 0.5 mm (and by how much), and tilt (knock) of any piece.
Run with IK_JAW_MU=0.3 (default) or 2.2.  python t_knock_trace.py [seed]"""
import sys, os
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
import mujoco
seed = int(sys.argv[1]) if len(sys.argv) > 1 else 3
print("IK_JAW_MU =", os.environ.get("IK_JAW_MU", "2.2 (default)"))
L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
w = SimWorld(L, seed=seed, arm="long", offset_frac=0.05, knight_tidy=True)
w.reset_arms()
mos = [Skills(w, k) for k in range(2)]
pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=seed)); pl.adjust = True
b = chess.Board(); pl.reset(b)
pl.scan = BoardScan(w, seed=seed); pl.scan_recentre = True
rng = np.random.default_rng(seed)
names = [n for n in w.names if w.where.get(n, ("",))[0] == "sq" and w.typ[n] != "N"]
pick = list(rng.permutation(names))[:6]
for n in pick:
    mag, ang = rng.uniform(3, 8), rng.uniform(0, 2 * np.pi)
    sq = L.square_of_xy(w.pos(n)[:2])
    w.put(n, L.square_xy(sq) + mag / 1000 * np.array([np.cos(ang), np.sin(ang)]), 0.0)
pl.rk, pl.mo = 1, mos[1]; pl.events, pl.t_ply, pl.adjust_log, pl.ctx = [], 0.0, [], {}
mujoco.mj_forward(w.m, w.d)

def moved(snap0, target):
    out = {}
    for n, v in w.snapshot().items():
        if n == target or n not in snap0:
            continue
        d = float(np.linalg.norm(v[0][:2] - snap0[n][0][:2]) * 1000)
        if d > 0.5:
            out[n] = round(d, 1)
    return out

orig = Player._recentre_one
def traced(self, name, sq, e):
    mo = self.mo
    s0 = w.snapshot()
    print(f"-- j'adoube {sq} ({name}) scan={e['magnitude_mm']:.1f} mm conf={e['conf']:.2f}", flush=True)
    ph = {}
    for meth in ("pick", "place", "flush", "put_down"):
        f = getattr(mo, meth)
        def wrap(*a, _f=f, _m=meth, **k):
            try:
                return _f(*a, **k)
            finally:
                m_ = moved(s0, name)
                kn = w.knocked(s0, {name})
                print(f"   after {_m}: non-target moved >0.5 mm: {m_} | knocked: {kn}", flush=True)
        setattr(mo, meth, wrap)
    try:
        return orig(self, name, sq, e)
    finally:
        for meth in ("pick", "place", "flush", "put_down"):
            mo.__dict__.pop(meth, None)
        self.mo.flush()
        print(f"   end: non-target moved: {moved(s0, name)} | knocked: {w.knocked(s0, {name})}", flush=True)
Player._recentre_one = traced
before = w.snapshot()
pl.start_of_turn_check(b)
mos[1].go_home()
print("FINAL knocked:", w.knocked(before, set(pick)))
print("log adjust:", [(r['sq'], round(r['before_mm'], 1), round(r.get('after_mm', -1), 1), r.get('failed', ''), r.get('note', '')) for r in pl.adjust_log])
