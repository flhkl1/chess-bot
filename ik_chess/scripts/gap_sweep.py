import sys, numpy as np, chess
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.world import SimWorld
from ik_chess.motion import *
from ik_chess.player import Player
from ik_chess.geometry import layout_for
from ik_chess.reach import check_reach
for gap in [float(x) for x in sys.argv[1:]]:
    b=chess.Board(); L=layout_for(0.04,'extended',near_gap=gap); w=SimWorld(L,seed=3,arm='extended'); w.reset_arms(); mo=Skills(w); p=Player(w,mo); p.reset(b)
    r=check_reach(w); out=[]
    for sq,tp in (('d8','Q'),('e8','K'),('c8','B'),('h8','R')):
        n=p.sq2name[sq]; plan=mo.plan_descent(n,w.pos(n)[:2],np.array([0,0.2,0.6,1,0]),mo.z_top)
        out.append((sq, None if plan is None else (round(plan['clear']*1000,1), plan.get('blocked',False))))
    print(gap,'gate ok',r['ok'],'worst tilt',r['worst_tilt'],r['bad'][:3],out,flush=True)
