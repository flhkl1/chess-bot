import sys, numpy as np, chess, mujoco
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.world import SimWorld
from ik_chess.arm import HOME_Q
from ik_chess.geometry import layout_for
w=SimWorld(layout_for(0.04,'extended'),seed=3,arm='extended'); rb=w.meta['robots'][0]
m=w.m
tot=sum(m.body_mass[b] for b in range(m.nbody) if m.body_rootid[b]==m.body(rb['prefix']+'base').id)
print('arm mass kg',tot)
for q in ([-1.7,-1.7,1.3,1.5,0,.3],[0,-1.5,1.3,1.5,0,.3],[0,-0.5,1.3,1.5,0,.3],[0,0.0,0.5,1.0,0,.3],[0,0.5,0.5,0.5,0,0.3]):
    w.srv.set_pose(np.array(q)); w.srv.wait(1.0)
    print(q,'force',np.round([w.d.actuator_force[i] for i in rb['act']][:4],2),'err',np.round(np.array(q)[:4]-w.srv.q()[:4],3))
for q in ([-1.7,-1.7,1.3,1.5,0,.3],[0,-0.5,1.3,1.5,0,.3]):
    w.srv.set_pose(np.array(q)); w.srv.wait(0.5); print(q)
    for i in range(w.d.ncon):
        c=w.d.contact[i]; print('  ',m.geom(c.geom1).name or m.body(m.geom_bodyid[c.geom1]).name, m.body(m.geom_bodyid[c.geom1]).name,'|', m.geom(c.geom2).name or '', m.body(m.geom_bodyid[c.geom2]).name, round(c.dist*1000,1))
