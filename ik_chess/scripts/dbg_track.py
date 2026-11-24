"""python dbg_track.py TRACE.npz F0 F1 STEP piece1 piece2 ... : positions of pieces over trace frames (default long-arm 57 mm layout)"""
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for
from ik_chess.world import SimWorld
z = np.load(sys.argv[1], allow_pickle=True)
q = z["q"]
f0, f1, st = int(sys.argv[2]), int(sys.argv[3]), int(sys.argv[4])
L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
w = SimWorld(L, seed=7, arm="long", offset_frac=0.25, knight_tidy=True)
for f in range(f0, f1, st):
    row = []
    for n in sys.argv[5:]:
        a = w.qadr[n]
        row.append(f"{n} {np.round(q[f][a:a+3], 3)}")
    print(f, "  ".join(row))
