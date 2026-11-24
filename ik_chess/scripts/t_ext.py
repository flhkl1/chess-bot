import sys, numpy as np, mujoco
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.world import SimWorld
from ik_chess.geometry import layout_for
from ik_chess.motion import *
sq=float(sys.argv[1]); arm=sys.argv[2]; L=layout_for(sq,arm); print('center',L.center,'scale',L.piece_scale)
w=SimWorld(L,seed=1,offset_frac=0.25,arm=arm)
seed=np.array([0,0.2,0.6,1.0,0])
for tilt in (0,10,20,30,40):
  bad=[]
  for f in 'adeh':
    for r in '1458':
      p=L.square_xyz(f+r)+[0,0,0.05]
      q5,e,te,he=w.kin.solve(p,0.5,tilt,seed)
      if e>1e-3 or te>2: 
        for q0 in ([0,0.5,0.5,1,0],[0,-0.5,0.8,1.2,0],[0,0.3,1.2,0.5,0]):
          q5,e,te,he=w.kin.solve(p,0.5,tilt,np.array(q0))
          if e<1e-3 and te<2: break
        else: bad.append(f+r)
  print('tilt',tilt,'unreachable @50mm:',bad)
