"""Stills of the scene: python snap.py out_prefix cam [cam...]   env IK_ARM (short|extended|long) IK_SQ IK_TWO=1"""
import sys, os, numpy as np, chess, mujoco, cv2
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.world import SimWorld
from ik_chess.geometry import layout_for, default_square
arm = os.environ.get('IK_ARM', 'short'); sq = float(os.environ.get('IK_SQ', default_square(arm)))
L = layout_for(sq, arm, two_robots=bool(os.environ.get('IK_TWO')))
w = SimWorld(L, seed=3, arm=arm)
w.setup(chess.Board()); w.reset_arms()
r = mujoco.Renderer(w.m, 540, 960)
for cam in sys.argv[2:]:
    r.update_scene(w.d, camera=cam); cv2.imwrite(f"{sys.argv[1]}_{cam}.png", cv2.cvtColor(r.render(), cv2.COLOR_RGB2BGR))
