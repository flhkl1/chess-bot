"""Overhead + diag view of one board size/border: python snap_overhead.py out.png arm sq border  (one process per config:
several MuJoCo renderers in one osmesa process corrupt each other)."""
import sys, numpy as np, chess, mujoco, cv2
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.world import SimWorld
from ik_chess.geometry import layout_for
out, arm, sq, bd = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
L = layout_for(sq, arm, border=bd, two_robots=True)
w = SimWorld(L, seed=3, arm=arm); w.setup(chess.Board()); w.reset_arms()
r = mujoco.Renderer(w.m, 360, 640)
ims = []
for cam in ("overhead", "diag"):
    r.update_scene(w.d, camera=cam); im = r.render().copy()
    cv2.putText(im, f"{cam}: {arm} {sq*1000:.1f} mm, border {bd*1000:.0f} mm", (8, 24), 0, 0.7, (255, 0, 0), 2)
    ims.append(im)
cv2.imwrite(out, cv2.cvtColor(np.hstack(ims), cv2.COLOR_RGB2BGR))
