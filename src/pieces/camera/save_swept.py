"""Save the arm working volume (xy projection + z) for plots: ARM=stock|extended BOARD_CELL=.. python save_swept.py OUT.npz"""
import os
import sys
import numpy as np
sys.path.insert(0, os.path.dirname(__file__))
import armgeom
P, n, nb = armgeom.swept_points()
rng = np.random.default_rng(0)
idx = rng.choice(len(P), 30000, replace=False)
np.savez_compressed(sys.argv[1], pts=P[idx].astype(np.float16), n_poses=n, n_board_poses=nb, reach_y=armgeom.max_reach_over_table(100000))
print(sys.argv[1], n, nb)
