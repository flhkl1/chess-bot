import sys, numpy as np, chess
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import default_square, layout_for
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.world import SimWorld
arm, sq = sys.argv[1], sys.argv[2]
b = chess.Board(); L = layout_for(default_square(arm), arm)
w = SimWorld(L, seed=3, arm=arm, offset_frac=0.1); w.reset_arms()
mo = Skills(w); p = Player(w, mo, "oracle"); p.reset(b)
n = p.sq2name[sq]; print('piece', n, 'mass kg', w.m.body_mass[w.bid[n]], 'z0', w.pos(n)[2])
mo.pick(n, w.pos(n)[:2]); print('after grasp: piece z', round(w.pos(n)[2], 4), 'jaw g', mo.srv.q()[5])
mo._go(mo.with_g([mo.q_now()[:5] + np.array([0, 0, 0, 0, 0])], mo.grasp_plan['g_hold'])); 
# lift straight up by retracing the plan column in reverse
qs = mo.grasp_plan['qs']; mo._go(mo.with_g(qs[::-1], mo.grasp_plan['g_hold'])); mo.flush()
print('after lift: piece z', round(w.pos(n)[2], 4), 'tilt', round(w.tilt_deg(n), 1), 'tcp z', round(mo.tcp_z(), 4))
mo.srv.wait(0.5)
print('after wait: piece z', round(w.pos(n)[2], 4), 'tilt', round(w.tilt_deg(n), 1))
