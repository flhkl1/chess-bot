"""Carry slip or release slide? For one piece in one ply: its position in the gripper frame (the fixed-pad link of the arm that carried it) for every
frame from its grasp to its release (plus a margin), the gripper's Cartesian acceleration, and the jaw opening at the first frame the piece moves
relative to the jaws.

  carry slip    : the in-jaw offset changes while the jaws are still closed (esp. in deceleration)
  release slide : the offset stays constant until the jaws open

  python diag_slip.py --ik-root <ik_chess dir> --prefix chunk10_mu04/g010 --ply 20 --piece b_R_1
Trace frames are 0.08 s apart (12.5 Hz): accelerations are central differences of the gripper position, a coarse but honest estimate.
"""
import argparse
import json
import pickle
import sys
from pathlib import Path

import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("--ik-root", type=Path, required=True)
ap.add_argument("--prefix", type=Path, required=True)
ap.add_argument("--ply", type=int, required=True)
ap.add_argument("--piece", required=True)
ap.add_argument("--margin", type=int, default=6, help="frames to show before the grasp and after the release")
a = ap.parse_args()
sys.path.insert(0, str(a.ik_root))
import mujoco  # noqa: E402

from ik_chess import scene  # noqa: E402

z = np.load(str(a.prefix) + ".trace.npz", allow_pickle=False)
meta = pickle.loads(z["meta"].tobytes())
model, mm = scene.build(meta["layout"], arm=meta["arm"], style=meta["style"])
q, plyarr, dt = z["q"], z["ply"], float(z["frame_period_s"])
ev = json.loads(str(z["events"]))
fr = np.flatnonzero(plyarr == a.ply)
evp = [e for e in ev if fr[0] <= e["frame"] <= fr[-1]]
g = next(e for e in evp if e["type"] == "grasp" and e["piece"] == a.piece)
r = next(e for e in evp if e["type"] == "release" and e["piece"] == a.piece and e["frame"] > g["frame"])
arm = int(g["arm"])
rb = mm["robots"][arm]
pf = rb["prefix"]
names = [model.body(i).name for i in range(model.nbody) if model.body(i).name.startswith(pf) and any(k in model.body(i).name for k in ("gripper", "jaw"))]
print("arm", arm, "bodies:", names, "| grasp frame", g["frame"], "release frame", r["frame"])
gb = model.body(pf + "gripper").id
jb = [model.body(n).id for n in names if "jaw" in n]
pb = model.body(a.piece).id
jaw_qadr = rb["qadr"][5]
d = mujoco.MjData(model)
F = list(range(g["frame"] - a.margin, r["frame"] + a.margin + 1))
rel, jaw, gpos = [], [], []
for f in F:
    d.qpos[:] = q[f]
    mujoco.mj_forward(model, d)
    R = d.xmat[gb].reshape(3, 3)
    rel.append(R.T @ (d.xpos[pb] - d.xpos[gb]) * 1000)             # piece position in the gripper frame, mm
    gpos.append(d.xpos[gb].copy())
    jaw.append(float(np.rad2deg(q[f][jaw_qadr])))
rel, jaw, gpos = np.array(rel), np.array(jaw), np.array(gpos)
acc = np.zeros(len(F))
acc[1:-1] = np.linalg.norm(gpos[2:] - 2 * gpos[1:-1] + gpos[:-2], axis=1) / dt ** 2          # m/s^2
vel = np.zeros(len(F))
vel[1:-1] = np.linalg.norm(gpos[2:] - gpos[:-2], axis=1) / (2 * dt)
i_g, i_r = F.index(g["frame"]), F.index(r["frame"])
base = rel[i_g + 1] if i_g + 1 < len(F) else rel[i_g]
dev = np.linalg.norm(rel - base, axis=1)
print("in-jaw offset (mm, gripper frame x,y,z) at the grasp frame:", np.round(rel[i_g], 1).tolist(), "| 3 frames later (settled in the jaws):", np.round(base, 1).tolist())
carry = slice(i_g + 2, i_r + 1)
imax = i_g + 2 + int(np.argmax(dev[carry]))
print(f"while the jaws are closed (grasp+2 .. release): max change of the in-jaw offset {dev[imax]:.1f} mm at frame {F[imax]}; at the release frame {dev[i_r]:.1f} mm; final offset {np.round(rel[i_r], 1).tolist()}")
moved = [i for i in range(i_g + 2, len(F)) if dev[i] > 1.0]
if moved:
    m = moved[0]
    print(f"first frame the piece moves more than 1 mm relative to the jaws: {F[m]} ({'BEFORE' if F[m] < r['frame'] else 'AT/AFTER'} the release frame {r['frame']}); jaw opening there {jaw[m]:.1f} deg (at the grasp frame {jaw[i_g]:.1f} deg, at the release frame {jaw[i_r]:.1f} deg); gripper speed {vel[m]:.2f} m/s, acceleration {acc[m]:.1f} m/s^2")
else:
    print("the piece never moves more than 1 mm relative to the jaws between grasp and release")
print("frame  jaw_deg  speed  accel  in-jaw offset (x,y,z mm)  change")
for k, f in enumerate(F):
    tag = " <- grasp" if f == g["frame"] else (" <- release" if f == r["frame"] else "")
    print(f"{f:>6} {jaw[k]:7.1f} {vel[k]:6.2f} {acc[k]:6.1f}   {np.round(rel[k], 1).tolist()}  {dev[k]:5.1f}{tag}")
