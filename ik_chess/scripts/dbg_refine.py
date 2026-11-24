import os, sys, numpy as np, chess
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.world import SimWorld
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.vision import Refiner
from ik_chess.geometry import layout_for
ARM=os.environ.get('IK_ARM','short'); SQ=float(os.environ.get('IK_SQ','0.030'))
b=chess.Board(sys.argv[1]); mv=chess.Move.from_uci(sys.argv[2])
L=layout_for(SQ,ARM,robot_white=b.turn); w=SimWorld(L,seed=int(os.environ.get('IK_SEED',3)),arm=ARM); w.reset_arms()
mo=Skills(w,0); p=Player(w,mo,'wrist',refiner=Refiner(w)); p.reset(b)
f=chess.square_name(mv.from_square); n=p.sq2name[f]; truth=w.pos(n)[:2]
r=p.play(b,mv); print(r.ok,r.phase,r.why)
for e in mo.refine_log: print('guess err mm',np.linalg.norm(np.array(e['guess'])-truth)*1000,'est err mm',np.linalg.norm(np.array(e['est'])-truth)*1000,'score',e['score'],e.get('applied'))
