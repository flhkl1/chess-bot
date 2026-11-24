import os, sys
from pathlib import Path
import numpy as np, chess
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.world import SimWorld
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.geometry import layout_for
fen,uci=sys.argv[1],sys.argv[2]
b=chess.Board(fen); L=layout_for(0.04,'extended',robot_white=b.turn)
w=SimWorld(L,seed=3,arm='extended'); w.reset_arms(); mo=Skills(w); p=Player(w,mo); p.reset(b)
first=[]; err=[0.0]
def hook(srv):
    d,m=w.d,w.m
    e=np.abs(srv.q_cmd[:5]-srv.q()[:5]); err[0]=max(err[0],float(e.max()))
    if int(srv.t/0.02)%10==0 and srv.t<3: print(round(srv.t,2),np.round(srv.q_cmd[:5],2),np.round(e,3))
    for i in range(d.ncon):
        c=d.contact[i]; b1,b2=m.body(m.geom_bodyid[c.geom1]).name,m.body(m.geom_bodyid[c.geom2]).name
        a=[x for x in (b1,b2) if x.startswith('r0_')]; pcs=[x for x in (b1,b2) if x[:2] in('w_','b_')]
        if a and pcs and not first: first.append((round(srv.t,2),a,pcs,round(float(c.dist)*1000,2)))
w.srv.hooks.append(hook)
r=p.play(b,chess.Move.from_uci(uci)); print(r.ok,r.phase,r.why); print("first arm-piece contact",first,"max track err rad",err)
