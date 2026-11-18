import sys, numpy as np, chess, cv2, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.world import SimWorld
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.vision import WristLocator
from ik_chess.geometry import layout_for
rot=float(sys.argv[1]) if len(sys.argv)>1 else 0; tr=float(sys.argv[2]) if len(sys.argv)>2 else 0
b=chess.Board(); L=layout_for(0.04,'extended'); w=SimWorld(L,seed=int(sys.argv[3]) if len(sys.argv)>3 else 3,arm='extended'); w.reset_arms(); mo=Skills(w); p=Player(w,mo); p.reset(b)
loc=WristLocator(w,0,rot,tr,seed=1)
names={'P':'pawn','N':'knight','B':'bishop','R':'rook','Q':'queen','K':'king'}
errs=[]
for sq in (sys.argv[5].split(',') if len(sys.argv)>5 else ['e7','b7','g7','d7','a7','h7','c8','e8','b8']):
    n=p.sq2name[sq]; c=w.pos(n)[:2]; g=L.square_xy(sq)
    plan=mo.plan_descent(n,g,np.array([0,0.2,0.6,1,0]),mo.z_top)
    if plan is None or plan.get('blocked'): print(sq,'no plan'); continue
    q=plan['qs'][0]; w.srv.set_pose(np.append(q,plan['g_open'])); 
    t0=time.time(); est,sc=loc.locate(names[w.typ[n]],bool(w.white[n]),g); 
    e0=np.linalg.norm(g-c)*1000; e1=np.linalg.norm(est-c)*1000; errs.append((e0,e1))
    print(sq,w.typ[n],'offset before %.1f mm -> after %.1f mm score %.2f (%.1fs)'%(e0,e1,sc,time.time()-t0))
    if sq==(sys.argv[5].split(',')[0] if len(sys.argv)>5 else 'e7'): cv2.imwrite(sys.argv[4] if len(sys.argv)>4 else '/tmp/x.png', cv2.cvtColor(np.hstack([loc.last['img'], np.repeat(loc.last['mask'][:,:,None]*255,3,2)]),cv2.COLOR_RGB2BGR))
print('mean before %.1f after %.1f'%tuple(np.mean(errs,0)))
