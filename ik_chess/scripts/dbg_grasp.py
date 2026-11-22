import os, sys
from pathlib import Path
import numpy as np, chess
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.world import SimWorld
from ik_chess.motion import *
from ik_chess.player import Player
from ik_chess.geometry import layout_for
ARM=os.environ.get('IK_ARM','extended'); SQ=float(os.environ.get('IK_SQ','0.040'))
b=chess.Board(sys.argv[2]) if len(sys.argv)>2 else chess.Board()
WH=bool(os.environ.get('WHITE')); b.turn=chess.WHITE if WH else chess.BLACK
w=SimWorld(layout_for(SQ,ARM,robot_white=WH),seed=3,arm=ARM)
q,*_=w.kin.solve([0.0,0.17,0.15],0.0,20,np.array([0,0.2,0.6,1.0,0])); w.srv.set_pose(np.append(q,0.6))
mo=Skills(w); p=Player(w,mo); p.reset(b)
n=p.sq2name[sys.argv[1]]
c=w.pos(n)[:2]; typ,gh,rg,hh=mo.spec(n)
gap=2*rg+OPEN_EXTRA; g_open=mo.g_for_gap(gap); zb=w.L.board_top
print("rg",rg,"gh",gh,"gap",gap,"g_open",g_open)
for ztop in (mo.z_top,):
 for tilt in (0,8,-8,15,-15):
  mo.gh_bump=float(os.environ.get('BUMP',0))
  res=[]
  for yaw in YAWS[::3]:
    tcp=mo.tcp_from_center(c,rg,yaw)
    qs=mo.column(tcp,zb+ztop,zb+gh,yaw,tilt,w.srv.q()[:5])
    if qs is None: continue
    worst=1;who=None
    for i,qq in enumerate(qs):
        d,ww=mo.cl.min_dist(mo.with_g([qq],g_open)[0],detail=True)
        if d<worst: worst,who,idx=d,ww,i
    res.append((round(worst*1000,1),int(np.degrees(yaw)),who if who else None,mo.kin.fk(qs[0])[0][2]))
  print(ztop,tilt,sorted(res,reverse=True)[:3])
