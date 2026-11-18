import sys, os, numpy as np, chess, mujoco, cv2
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.world import SimWorld
from ik_chess.geometry import layout_for
w = SimWorld(layout_for(0.04, 'extended'), seed=3, arm='extended'); w.setup(chess.Board())
r = mujoco.Renderer(w.m, 400, 640)
poses = {"A":[0,-1.7,1.6,1.0,0,0.3],"B":[0,-1.5,1.5,0.5,0,0.3],"C":[0,-1.2,1.3,1.2,0,0.3],"D":[0,-1.74,1.69,0.9,0,0.3]}
imgs=[]
for k,q in poses.items():
    w.srv.set_pose(np.array(q)); r.update_scene(w.d, camera="view"); im=r.render().copy()
    p=w.kin.fk(np.array(q[:5]))[0]; print(k,p)
    cv2.putText(im,k,(10,30),0,1,(255,0,0),2); imgs.append(im)
cv2.imwrite(sys.argv[1], cv2.cvtColor(np.vstack([np.hstack(imgs[:2]),np.hstack(imgs[2:])]),cv2.COLOR_RGB2BGR))
