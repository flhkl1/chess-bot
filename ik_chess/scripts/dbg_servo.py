import sys, numpy as np, chess
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.world import SimWorld
from ik_chess.arm import HOME_Q
from ik_chess.geometry import layout_for
w=SimWorld(layout_for(0.04,'extended'),seed=3,arm='extended')
rb=w.meta['robots'][0]
for j,(a,b) in {1:(-1.5,-0.5),2:(0.6,1.4),0:(-1.5,-0.5)}.items():
  for T in (0.5,1.0,2.0):
    q0=HOME_Q.copy(); q0[j]=a; q0[2 if j!=2 else 2]=q0[2]; w.srv.set_pose(q0)
    w.srv.wait(0.5)
    q1=q0.copy(); q1[j]=b
    n=int(T/w.srv.dt); mx=0; fm=0
    for k in range(1,n+1):
        s=k/n; s=s*s*(3-2*s)   # smoothstep
        w.srv.tick(q0+(q1-q0)*s)
        mx=max(mx,abs(w.srv.q_cmd[j]-w.srv.q()[j])); fm=max(fm,abs(w.d.actuator_force[rb['act'][j]]))
    print('joint',j,'T',T,'peak speed',round(1.5*(b-a)/T,2),'max err',round(mx,3),'max force',round(fm,2))
