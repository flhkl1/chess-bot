"""Rebuild the game world at the saved state and inspect a grasp: python dbg_state.py PREFIX SQUARE"""
import sys, pickle, numpy as np, chess
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import default_square, layout_for
from ik_chess.motion import Skills, YAWS
from ik_chess.player import Player
from ik_chess.world import SimWorld
import chess.pgn
prefix, sqn = sys.argv[1], sys.argv[2]
st = pickle.load(open(prefix + ".state.pkl", "rb"))
L = layout_for(default_square("long"), "long", two_robots=True, border=0.025)
w = SimWorld(L, seed=7, arm="long", offset_frac=0.10); w.reset_arms()
mos = [Skills(w, k) for k in range(2)]; pl = Player(w, mos, "oracle"); pl.reset(chess.Board()); pl.restore(st["ck"])
k = 1 if int(sqn[1]) <= 4 else 0
mo = mos[k]; nm = pl.sq2name[sqn]
mo.leave_home(); mo.flush()
print('piece', nm, w.pos(nm), 'neighbours:', {s: n for s, n in pl.sq2name.items() if abs(ord(s[0]) - ord(sqn[0])) <= 1 and abs(int(s[1]) - int(sqn[1])) <= 1})
for bump in (0.0, 0.006, 0.012):
    mo.gh_bump = bump
    plan = mo.plan_descent(nm, w.pos(nm)[:2], mo.q_now()[:5], mo.z_top)
    print('bump', bump, None if plan is None else (plan['clear'], plan['tilt'], np.degrees(plan['yaw']), plan.get('blocked')))
    if plan is not None:
        qs = plan['qs']
        worst = (1, None)
        for q in mo.densify(mo.with_g(qs, plan['g_open'])):
            d, who = mo.cl.min_dist(q, detail=True)
            if d < worst[0]: worst = (d, who)
        print('   worst', worst)
