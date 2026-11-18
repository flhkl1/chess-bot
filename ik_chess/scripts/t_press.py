import os, sys
from pathlib import Path
import numpy as np, chess
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.world import SimWorld
from ik_chess.motion import Skills
from ik_chess.geometry import layout_for
ARM=os.environ.get('IK_ARM','extended'); SQ=float(os.environ.get('IK_SQ','0.040'))
L=layout_for(SQ,ARM); w=SimWorld(L,seed=3,arm=ARM); w.setup(chess.Board())
q,*_=w.kin.solve([0.0,0.17,0.15],0.0,20,np.array([0,0.2,0.6,1.0,0])); w.srv.set_pose(np.append(q,0.6))
mo=Skills(w,log=print)
seen=set()
def hook(srv):
    d,m=w.d,w.m
    for i in range(d.ncon):
        c=d.contact[i]
        b1,b2=m.body(m.geom_bodyid[c.geom1]).name,m.body(m.geom_bodyid[c.geom2]).name
        if (b1.startswith('r0_') or b2.startswith('r0_')) and 'btn' in (b1+b2) or 'clock' in (b1+b2):
            k=(m.geom(c.geom1).name,b1,m.geom(c.geom2).name,b2)
            if k not in seen: seen.add(k); print('CONTACT',k,round(c.dist*1000,2))
w.srv.hooks.append(hook)
cnt=[0]
def h2(srv):
    d=w.d
    if True:
        cnt[0]+=1
        if cnt[0]%40==0:
            rb=w.meta['robots'][0]
            print('STUCK err',np.round(np.array([d.ctrl[i] for i in rb['act']])-np.array([d.qpos[a] for a in rb['qadr']]),4),'force',np.round([d.actuator_force[i] for i in rb['act']],2))
w.srv.hooks.append(h2)
who=sys.argv[1] if len(sys.argv)>1 else 'b'
try: mo.press(L.button_xy(who=='w'),who)
except Exception as e: print("FAIL",e)
print("max depth mm",{k:v*1000 for k,v in mo.max_btn.items()}, "tcp z",mo.tcp_z(),"button_top",L.button_top, "travel", L.button_travel)
import mujoco
d,m=w.d,w.m
for i in range(d.ncon):
    c=d.contact[i]; n1,n2=m.geom(c.geom1).name or m.body(m.geom_bodyid[c.geom1]).name, m.geom(c.geom2).name or m.body(m.geom_bodyid[c.geom2]).name
    print("contact",n1,n2,round(c.dist*1000,2))
