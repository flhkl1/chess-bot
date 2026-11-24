import sys, numpy as np, chess, cv2
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.world import SimWorld
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.vision import WristLocator, project, cam_pose
from ik_chess.geometry import layout_for
b=chess.Board(); L=layout_for(0.03,'short',robot_white=True); w=SimWorld(L,seed=3,arm='short'); w.reset_arms(); mo=Skills(w); p=Player(w,mo); p.reset(b)
loc=WristLocator(w,0)
sq=sys.argv[2]; n=p.sq2name[sq]; c=w.pos(n)[:2]; g=L.square_xy(sq)
plan=mo.plan_descent(n,g,np.array([0,0.2,0.6,1,0]),mo.z_top); q=plan['qs'][0]; w.srv.set_pose(np.append(q,plan['g_open']))
est,sc=loc.locate('pawn',True,g); print('true',c,'guess',g,'est',est,'err mm',np.linalg.norm(est-c)*1000,'score',sc)
img=loc.last['img'].copy(); R,t=cam_pose(w,'r0_wrist')
for xy,col in ((c,(0,255,0)),(est,(255,0,0))):
    P=np.array([[xy[0],xy[1],L.board_top+z] for z in (0,0.01,0.02,0.03)]); px,_=project(P,R,t,loc.fovy,(640,360))
    for pt in px: cv2.circle(img,tuple(int(v) for v in pt),4,col,-1)
cv2.imwrite(sys.argv[1],cv2.cvtColor(np.hstack([img,np.repeat(loc.last['mask'][:,:,None]*255,3,2)]),cv2.COLOR_RGB2BGR))
