"""Small fixture from a trace: the commanded (ctrl) and measured arm angles of one robot over a frame window. python make_ctrl_fixture.py TRACE.npz F0 F1 ROBOT OUT.npz"""
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for
from ik_chess.world import SimWorld
z = np.load(sys.argv[1], allow_pickle=True)
f0, f1, k = int(sys.argv[2]), int(sys.argv[3]), int(sys.argv[4])
L = layout_for(0.057, "long", two_robots=True, border=0.015, piece_set="dgt_plastic_95")
w = SimWorld(L, seed=4, arm="long", offset_frac=0.25, knight_tidy=True)
qa = w.meta["robots"][k]["qadr"][:5]
q = np.array([[z["q"][f][a] for a in qa] for f in range(f0, f1)])
c = z["ctrl"][f0:f1][:, 6 * k:6 * k + 5]
np.savez(sys.argv[5], q=q.astype(np.float32), ctrl=c.astype(np.float32), frame_period_s=float(z["frame_period_s"]))
print("saved", sys.argv[5], q.shape, "pan ctrl max", float(c[:, 0].max()), "pan q max", float(q[:, 0].max()))
