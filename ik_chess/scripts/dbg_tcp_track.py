"""World TCP and arm-joint torque along trace frames: python dbg_tcp_track.py TRACE.npz F0 F1 STEP ROBOT [border] [set]"""
import sys
from pathlib import Path
import numpy as np, mujoco
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for
from ik_chess.world import SimWorld
z = np.load(sys.argv[1], allow_pickle=True)
f0, f1, st, k = int(sys.argv[2]), int(sys.argv[3]), int(sys.argv[4]), int(sys.argv[5])
border = float(sys.argv[6]) if len(sys.argv) > 6 else 0.015
pset = sys.argv[7] if len(sys.argv) > 7 else "dgt_plastic_95"
L = layout_for(0.057, "long", two_robots=True, border=border, piece_set=pset)
w = SimWorld(L, seed=4, arm="long", offset_frac=0.25, knight_tidy=True)
rb = w.meta["robots"][k]
tau = np.abs(z["qfrc_actuator"])
print("board_top", round(L.board_top, 4), "board y range", round(L.center[1] - 4 * L.square, 3), round(L.center[1] + 4 * L.square, 3))
for f in range(f0, f1, st):
    q = z["q"][f]
    w.d.qpos[:len(q)] = q
    mujoco.mj_kinematics(w.m, w.d)
    tcp = w.d.site_xpos[rb["site"]].copy()
    ql = [round(float(q[a]), 2) for a in rb["qadr"][:5]]
    print(f, "TCP world", np.round(tcp, 3), "joints", ql, "tau%stall", np.round(tau[f][6 * k:6 * k + 5] / 2.94 * 100).astype(int).tolist())
