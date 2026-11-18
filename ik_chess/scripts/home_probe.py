import sys, itertools, numpy as np, chess
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.world import SimWorld
from ik_chess.motion import Skills
from ik_chess.geometry import layout_for
L=layout_for(0.04,'extended',two_robots=True); w=SimWorld(L,seed=3,arm='extended'); w.setup(chess.Board())
mo=Skills(w,0)
res=[]
for pan,lift,el,wf in itertools.product((-1.7,-1.4,1.4,1.7),(-1.7,-1.2,-0.6),(0.8,1.3,1.69),(0.3,0.9,1.5)):
    q=np.array([pan,lift,el,wf,0,0.3]); cl=mo.cl.min_dist(q); p=w.kin.fk(q[:5])[0]
    res.append((cl,pan,lift,el,wf,np.round(p,3)))
res.sort(key=lambda r:-r[0])
for r in res[:12]: print(round(r[0]*1000,1),r[1:])
