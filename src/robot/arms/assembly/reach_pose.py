#!/usr/bin/env python3
"""Pose the long (+140/+150) SO-101 with its gripper tip hovering over a far square of a 57 mm board and write it as a coloured PLY.

  python src/robot/arms/assembly/reach_pose.py [square=e8] [tip_height_mm=190]

Board frame (metres, z up): board centred on the origin, a-file at -x, rank 1 at -y (near the arm), board top at z=23.5 mm; the arm stands behind the near
edge (pan axis border+50 mm = 75 mm behind the playing area, mid-side) and points +y. Output: so101_long_reach_<square>.ply (long links orange, as so101_long_*.ply).
Joint angles come from a small numerical IK on (pan, lift, elbow, wrist_flex) for the TCP site `gripperframe`, gripper pitched ~75 deg downward.
"""
from __future__ import annotations
import sys
from pathlib import Path
import mujoco, numpy as np
from scipy.optimize import least_squares
sys.path.insert(0, str(Path(__file__).resolve().parent))
import build_assembly as B

S = 0.057
sq = sys.argv[1] if len(sys.argv) > 1 else "e8"
tip_h = float(sys.argv[2]) / 1000 if len(sys.argv) > 2 else 0.19
m = B.arm_model("long"); d = mujoco.MjData(m)
pan_xy = np.array([0.0, -(4 * S + B.BORDER + 0.050)])  # pan axis 75 mm behind the playing area (25 mm border + 50 mm)
tgt = np.array([((ord(sq[0]) - 97) - 3.5) * S, ((int(sq[1]) - 1) - 3.5) * S, tip_h])
names = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex"]
# arm local frame: base at origin pointing +x; pan axis at x=0.0388. Rotate board target into it (arm points +y in board frame).
rel = tgt[:2] - pan_xy
loc_t = np.array([rel[1] + 0.0388353, -rel[0], tip_h])  # board +y -> local +x, board +x -> local -y
site = m.site("gripperframe").id; grip = m.body("gripper").id
PITCH = np.deg2rad(75)

def setq(q):
    d.qpos[:] = 0
    for n, v in zip(names, q): d.qpos[m.joint(n).qposadr[0]] = v
    d.qpos[m.joint("gripper").qposadr[0]] = 0.35
    mujoco.mj_forward(m, d)

def res(q):
    setq(q); p = d.site_xpos[site]; v = p - d.xpos[grip]; v = v / np.linalg.norm(v)
    return np.r_[p - loc_t, 0.3 * (v[2] + np.sin(PITCH))]

best = None
for q0 in ([0, 0.3, 0.3, 0.5], [0, 0.8, -0.8, 0.8], [0, 0.5, 0.2, -0.5], [0, 1.0, -0.3, 0.3]):
    r = least_squares(res, q0, bounds=([-1.9, -1.74, -1.69, -1.65], [1.9, 1.74, 1.69, 1.65]))
    if best is None or r.cost < best.cost: best = r
q = best.x; setq(q)
print("joints (rad):", dict(zip(names, np.round(q, 3))), "residual mm:", np.round(res(q)[:3] * 1000, 1), "tip", np.round(d.site_xpos[site], 3))
B.POSES["reach"] = dict(zip(names, q)) | dict(wrist_roll=0.0, gripper=0.35)
mesh = B.place(B.arm_mesh("long", "reach", True), (0, 0))
mesh.export(Path(__file__).resolve().parent / f"so101_long_reach_{sq}.ply")
print("bounds", mesh.bounds.round(3).tolist())
