import sys, itertools, numpy as np, chess
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.world import SimWorld
from ik_chess.motion import Skills
from ik_chess.arm import HOME_Q
from ik_chess.geometry import layout_for
L=layout_for(0.04,'extended'); w=SimWorld(L,seed=3,arm='extended'); w.setup(chess.Board()); mo=Skills(w)
pan=L.robot_pan_axis(0); sc=1.29
for z,d in itertools.product((0.17*sc,0.2*sc),(0.11,0.13,0.16)):
    p=np.array([pan[0],pan[1]+d,z])
    for seed in (HOME_Q[:5], np.array([0.0,-0.3,0.9,1.0,0]), np.array([0.0,0.2,0.6,1.0,0])):
        for tilt,yw in itertools.product((0,10),(0.0,np.pi/2)):
            q5,e,te,he=w.kin.solve(p,yw,tilt,seed,iters=80)
            cl=mo.cl.min_dist(np.append(q5,0.3)) if e<2e-3 else None
            print(round(z,3),d,tilt,round(yw,2),round(e*1000,1),round(te,1),round(float(he),2),None if cl is None else round(cl*1000,1))
