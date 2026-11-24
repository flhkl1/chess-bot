import sys, numpy as np, chess
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.world import SimWorld
from ik_chess.motion import *
from ik_chess.player import Player
from ik_chess.geometry import layout_for
for white in (False,True):
    b=chess.Board(); L=layout_for(0.04,'extended',robot_white=white); w=SimWorld(L,seed=3,arm='extended'); w.reset_arms(); mo=Skills(w); p=Player(w,mo); p.reset(b)
    r=mo.ready_pose(); q0=w.srv.q_cmd.copy(); r=r.copy(); r[5]=q0[5]
    pts=mo._joint_path(q0,r); worst=1; wh=None
    for q in mo.densify(pts):
        d,ww=mo.cl.min_dist(q,detail=True)
        if d<worst: worst,wh=d,ww
    print(white,np.round(r,2),round(worst*1000,1),wh)
