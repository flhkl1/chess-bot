"""Replay Servo.run_mj on a saved waypoint list and print the commanded joint ranges (tick stubbed).  python replay_runmj.py FIXTURE.npy TRACE.npz FRAME ROBOT
Env IK_SPLINE_MAX_DEV=100 disables the PCHIP fallback (the OLD behaviour)."""
import sys
from pathlib import Path
import numpy as np, mujoco
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for
from ik_chess.world import SimWorld
from ik_chess.motion import Skills
import ik_chess.arm as arm
P = np.load(sys.argv[1])
z = np.load(sys.argv[2], allow_pickle=True)
f0, k = int(sys.argv[3]), int(sys.argv[4])
L = layout_for(0.057, "long", two_robots=True, border=0.015, piece_set="dgt_plastic_95")
w = SimWorld(L, seed=4, arm="long", offset_frac=0.25, knight_tidy=True)
q = z["q"][f0]
w.d.qpos[:len(q)] = q
mujoco.mj_forward(w.m, w.d)
mo = Skills(w, k)
srv = mo.srv
srv.q_cmd = P[0].copy()
cmd = []
srv.tick = lambda q6: cmd.append(np.asarray(q6, float).copy())
try:
    srv.run_mj(list(P[1:]))
except Exception as e:
    print("run_mj raised:", type(e).__name__, str(e)[:120])
C = np.array(cmd)
print("SPLINE_MAX_DEV", arm.SPLINE_MAX_DEV, "| spline deviation", round(getattr(srv, "last_spline_dev", -1), 3), "fallback", getattr(srv, "last_spline_fallback", None), "| T", round(srv.last_run.get("T", 0), 2), "s", len(C), "ticks")
if len(C):
    print("commanded joint min", np.round(C.min(0), 2).tolist(), "max", np.round(C.max(0), 2).tolist())
    print("waypoint   joint min", np.round(P.min(0), 2).tolist(), "max", np.round(P.max(0), 2).tolist())
