"""Render the overhead view with given joint poses: python snap_pose.py out.png arm sq border '[[q robot0],[q robot1]]'"""
import sys, json, numpy as np, chess, mujoco, cv2
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for
from ik_chess.world import SimWorld
out, arm, sq, bd, poses = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4]), json.loads(sys.argv[5])
L = layout_for(sq, arm, border=bd, two_robots=True); w = SimWorld(L, seed=3, arm=arm); w.setup(chess.Board())
for s, q in zip(w.servos, poses): s.set_pose(np.array(q))
r = mujoco.Renderer(w.m, 360, 640); r.update_scene(w.d, camera="overhead")
cv2.imwrite(out, cv2.cvtColor(r.render(), cv2.COLOR_RGB2BGR))
