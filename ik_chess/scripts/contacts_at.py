"""Contacts (geom pairs, penetration mm) at trace frames: python contacts_at.py TRACE.npz F1 F2 ... [--border b --set s]"""
import sys
from pathlib import Path
import numpy as np, mujoco
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for
from ik_chess.world import SimWorld
args = [a for a in sys.argv[2:] if not a.startswith("--")]
z = np.load(sys.argv[1], allow_pickle=True)
L = layout_for(0.057, "long", two_robots=True, border=0.015, piece_set="dgt_plastic_95")
w = SimWorld(L, seed=4, arm="long", offset_frac=0.25, knight_tidy=True)
for f in [int(a) for a in args]:
    q = z["q"][f]
    w.d.qpos[:len(q)] = q
    w.d.qvel[:] = 0
    mujoco.mj_forward(w.m, w.d)
    out = []
    for i in range(w.d.ncon):
        c = w.d.contact[i]
        n1 = w.m.body(w.m.geom_bodyid[c.geom1]).name; n2 = w.m.body(w.m.geom_bodyid[c.geom2]).name
        if ("r1_" in n1 or "r1_" in n2) and not (n1.startswith("r1_") and n2.startswith("r1_")):
            out.append((n1, n2, round(float(c.dist) * 1000, 2)))
    print(f, sorted(set(out))[:8])
