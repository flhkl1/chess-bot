import sys, itertools, numpy as np, chess, mujoco
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.world import SimWorld
from ik_chess.geometry import layout_for
w=SimWorld(layout_for(0.04,'extended',two_robots=True),seed=3,arm='extended'); w.setup(chess.Board())
m=w.m; rb=w.meta['robots'][0]
res=[]
for pan,lift,el,wf in itertools.product((-1.7,),(-1.74,-1.3,-0.9,-0.5,0.0),(0.0,0.5,1.0,1.69),(-1.0,0.0,1.0,1.65)):
    q=np.array([pan,lift,el,wf,0,0.3]); w.srv.set_pose(q); mujoco.mj_forward(m,w.d)
    n=0
    for i in range(w.d.ncon):
        c=w.d.contact[i]; b1,b2=m.body(m.geom_bodyid[c.geom1]).name,m.body(m.geom_bodyid[c.geom2]).name
        if (b1.startswith('r0_') or b2.startswith('r0_')) and c.dist<0.003 and not (b1.startswith('r0_') and b2.startswith('r0_') and False): n+=1
    w.srv.wait(0.6)
    f=max(abs(w.d.actuator_force[i]) for i in rb['act'][:4]); p=w.kin.fk(q[:5])[0]
    res.append((n,round(f,2),pan,lift,el,wf,np.round(p,3)))
res.sort(key=lambda r:(r[0],r[1]))
for r in res[:10]: print(r)
