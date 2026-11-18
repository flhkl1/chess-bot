import sys, os, numpy as np, chess, mujoco
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import cv2
from ik_chess.world import SimWorld
from ik_chess.geometry import layout_for
arm = os.environ.get('IK_ARM','extended'); sq=float(os.environ.get('IK_SQ','0.040'))
w = SimWorld(layout_for(sq, arm), seed=3, arm=arm)
w.setup(chess.Board())
q, *_ = w.kin.solve([0.0, 0.17, 0.15], 0.0, 20, np.array([0, 0.2, 0.6, 1.0, 0]))
w.srv.set_pose(np.append(q, 0.6))
r = mujoco.Renderer(w.m, 540, 960)
for cam in sys.argv[2:]:
    r.update_scene(w.d, camera=cam); cv2.imwrite(f"{sys.argv[1]}_{cam}.png", cv2.cvtColor(r.render(), cv2.COLOR_RGB2BGR))
