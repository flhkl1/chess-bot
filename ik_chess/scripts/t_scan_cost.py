"""Measure the board check's cost (issue #112): one rendered frame per camera (sim stand-in for the capture) and one locate_pieces (+ board refine) call.  python t_scan_cost.py [n]"""
import sys, time
from pathlib import Path
import chess
import mujoco
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for
from ik_chess.world import SimWorld
from ik_chess.boardscan import BoardScan
n = int(sys.argv[1]) if len(sys.argv) > 1 else 3
L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
w = SimWorld(L, seed=3, arm="long", offset_frac=0.05, knight_tidy=True)
w.reset_arms()
sc = BoardScan(w, seed=3)
b = chess.Board()
sc.scan(b)                                   # warm-up
rt, ct, tt = [], [], []
for _ in range(n):
    mujoco.mj_forward(w.m, w.d)
    t0 = time.perf_counter()
    for cn in ("overhead", "diag"):
        sc.r.update_scene(w.d, camera=cn); sc.r.render()
    rt.append(time.perf_counter() - t0)
    t0 = time.perf_counter(); sc.scan(b); tt.append(time.perf_counter() - t0); ct.append(sc.last_compute_s)
print(f"render 2 frames (osmesa, 1280x720): {np.mean(rt):.2f} s | locate_pieces+refine: {np.mean(ct):.2f} s | whole scan(): {np.mean(tt):.2f} s")
