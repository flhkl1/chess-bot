import os, sys, numpy as np, chess, mujoco, cv2
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.world import SimWorld
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.geometry import layout_for
b=chess.Board(); b.turn=chess.BLACK
L=layout_for(0.04,'extended'); w=SimWorld(L,seed=3,arm='extended'); w.reset_arms(); mo=Skills(w); p=Player(w,mo); p.reset(b)
r=mujoco.Renderer(w.m,360,640)
out=[]
for sq in sys.argv[2:]:
    n=p.sq2name[sq]; c=w.pos(n)[:2]
    plan=mo.plan_descent(n,c,mo.ready_pose()[:5] if False else np.array([0,0.2,0.6,1,0]),mo.z_top)
    qs=plan['qs']
    for q in (qs[0],qs[len(qs)//2],qs[-1]):
        w.srv.set_pose(np.append(q,plan['g_open']))
        r.update_scene(w.d,camera='r0_wrist'); im=r.render().copy(); cv2.putText(im,sq,(10,30),0,1,(255,0,0),2); out.append(im)
cv2.imwrite(sys.argv[1],cv2.cvtColor(np.vstack([np.hstack(out[i:i+3]) for i in range(0,len(out),3)]),cv2.COLOR_RGB2BGR))
