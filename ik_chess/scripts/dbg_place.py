import sys, numpy as np, chess
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.world import SimWorld
from ik_chess.motion import *
from ik_chess.player import Player
from ik_chess.geometry import layout_for
fen,frm,to=sys.argv[1:4]
b=chess.Board(fen); L=layout_for(0.04,'extended',robot_white=b.turn); w=SimWorld(L,seed=3,arm='extended'); w.reset_arms(); mo=Skills(w); p=Player(w,mo); p.reset(b)
n=p.sq2name[frm]; mo.pick(n,w.pos(n)[:2]); mo.flush()
tgt=L.square_xy(to); name=mo.held
typ,gh,rg,hh=mo.spec(name); g_hold=mo.grasp_plan['g_hold']; g_open=mo.g_for_gap(2*rg+OPEN_EXTRA)
for tilt in mo.tilts:
    res=[]
    for yaw in YAWS[::3]:
        qs=mo.place_column(tgt,yaw,tilt,mo.z_top,mo.q_now()[:5])
        if qs is None: continue
        worst=1;wh=None
        for g in (g_hold,g_open):
            for q in mo.densify(mo.with_g(qs,g)):
                d,ww=mo.cl.min_dist(q,name,mo.rel,detail=True)
                if d<worst: worst,wh=d,ww
        res.append((round(worst*1000,1),int(np.degrees(yaw)),wh[2:] if wh else None))
    print(tilt,len(res),sorted(res,key=lambda r:-r[0])[:3])
