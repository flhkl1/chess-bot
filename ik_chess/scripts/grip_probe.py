"""Measured squeeze: grasp a pawn, rook, king and queen (oracle perception, one robot), hold still, and read the contact normal force per pad from MuJoCo
(mj_contactForce on every contact between the piece's geoms and the robot's jaw geoms), then the slip margin 2 mu N / (m sqrt(g^2 + a^2)) at the given accelerations.
python scripts/grip_probe.py [--sq e2 ...] ; mu from IK_JAW_MU / scene.jaw_mu(), also printed for 0.3 / 0.5 / 0.8."""
import sys
from pathlib import Path
import chess, mujoco
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.world import SimWorld

L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
w = SimWorld(L, seed=4, arm="long", offset_frac=0.02, knight_tidy=True)
w.reset_arms()
mos = [Skills(w, k) for k in range(2)]
pl = Player(w, mos, "oracle")
b = chess.Board()
pl.reset(b)
G = 9.81
for sq in ("e2", "a1", "e1", "d1", "g1"):                                   # pawn, rook, king, queen, knight (white, robot_for)
    name = pl.sq2name[sq]
    mo = mos[pl.robot_for(True)]
    mo.pick(name, w.pos(name)[:2])
    mo.srv.wait(1.0)
    gs = set(int(g) for g in mo.cl.piece_g[name])
    f6 = np.zeros(6)
    per = {}
    for i in range(w.d.ncon):
        c = w.d.contact[i]
        g1, g2 = int(c.geom1), int(c.geom2)
        if g1 in gs or g2 in gs:
            o = g2 if g1 in gs else g1
            if o in gs:
                continue
            bn = w.m.body(w.m.geom_bodyid[o]).name
            if "jaw" in bn or "gripper" in bn:
                mujoco.mj_contactForce(w.m, w.d, i, f6)
                per[bn] = per.get(bn, 0.0) + float(f6[0])
    m = float(w.m.body_mass[w.bid[name]])
    ns = sorted(per.values())
    n_pad = min(ns) if len(ns) >= 2 else (ns[0] if ns else 0.0)
    out = f"{sq} {mo.spec(name)[0]:7s} mass {m*1000:.1f} g  pad normal force per body {({k: round(v, 2) for k, v in per.items()})} N  (min pad {n_pad:.2f} N)"
    for mu in (0.3, 0.5, 0.8):
        out += "  | mu %.1f margin(a=0 / 3.1 / 6 m/s2) %s" % (mu, " / ".join(f"{2 * mu * n_pad / (m * np.hypot(G, a)):.1f}" for a in (0.0, 3.1, 6.0)))
    print(out, flush=True)
    mo._open(mo.grasp_plan["g_open"])
    mo.held = None
    mo.go_home()
    break if False else None
    # reset the world so the next piece starts from the standard setup
    w.setup(b)
    pl.reset(b)
    for m_ in mos:
        m_.held = None
