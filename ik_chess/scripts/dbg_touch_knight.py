"""Who touches the neighbour in test_knight_grasp_tolerates_4mm_offset? python dbg_touch_knight.py [uci=b1c3] [dir=+x]  (IK_HOME=center|side selects the home)
Replays the test (first pick shifted 4 mm) with a per-tick hook: every contact between an arm geom and a non-target piece is printed once per (geom, piece) with time, arm phase (`_kind`),
TCP, depth, plus the planner log lines of the move (issue #113: the centred home touched w_B_0 at b1c3 +x)."""
import sys
from pathlib import Path
import chess, mujoco, numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.vision import Refiner
from ik_chess.world import SimWorld

uci = sys.argv[1] if len(sys.argv) > 1 else "b1c3"
ang = {"+x": 0.0, "-x": np.pi, "+y": np.pi / 2, "-y": -np.pi / 2}[sys.argv[2] if len(sys.argv) > 2 else "+x"]
L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
w = SimWorld(L, seed=4, arm="long", offset_frac=0.02, knight_tidy=True)
w.reset_arms()
lines = []
mos = [Skills(w, k, log=lines.append) for k in range(2)]
pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=4))
pl.adjust = True
b = chess.Board()
pl.reset(b)
print("home q", [np.round(q[:5], 3).tolist() for q in w.home_q], "powered_only", w.home_powered_only)
off = 0.004 * np.array([np.cos(ang), np.sin(ang)])
orig = Skills.pick
first = {"n": 0}


def pick(self, name, c_xy, *a, **kw):
    if first["n"] == 0:
        first["n"] = 1
        c_xy = np.asarray(c_xy, float)[:2] + off
    return orig(self, name, c_xy, *a, **kw)


Skills.pick = pick
m = w.m
seen = {}
piece_of_geom = {}
for n in w.names:
    bid = w.bid[n]
    for g in range(m.ngeom):
        if m.geom_bodyid[g] == bid:
            piece_of_geom[g] = n
arm_g = {}
for k, rb in enumerate(w.meta["robots"]):
    for g in range(m.ngeom):
        bb = m.geom_bodyid[g]
        while bb > 0 and bb != rb["base"]:
            bb = m.body_parentid[bb]
        if bb == rb["base"]:
            arm_g[g] = k


def hook(srv):
    d = w.d
    for i in range(d.ncon):
        c = d.contact[i]
        for ga, gp in ((c.geom1, c.geom2), (c.geom2, c.geom1)):
            if ga in arm_g and gp in piece_of_geom and c.dist < 0.0005:
                k = arm_g[ga]
                key = (m.geom(ga).name or m.body(m.geom_bodyid[ga]).name, piece_of_geom[gp])
                if key not in seen:
                    rb = w.meta["robots"][k]
                    seen[key] = (round(float(w.clock.t), 3), mos[k]._kind, k, round(float(c.dist) * 1000, 2), np.round(d.site_xpos[rb["site"]], 3).tolist(), mos[k].held)


w.clock.hooks.append(hook)
pl.touch, pl.handled = {}, set()
r = pl.play(b, chess.Move.from_uci(uci))
print("RESULT ok", r.ok, r.phase, r.why, "touches", r.touches, "drag", r.drag)
for k_, v in sorted(seen.items(), key=lambda kv: kv[1][0]):
    print("contact", k_, v)
for l_ in lines:
    if any(s in l_ for s in ("travel_to_pick", "pick ", "ready pose", "leave_home", "go_home", "plan", "clearance", "route", "via")):
        print("LOG", l_[:230])
