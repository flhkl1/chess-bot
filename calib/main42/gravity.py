"""Gravity torque on each joint (no spring) at the 80 touch poses (whole board, jaw tip on the board) and at the e4 grasp pose, from the
twin's MuJoCo masses. qfrc_bias at zero velocity = the torque the servos must hold."""
import sys, json, numpy as np, mujoco
sys.path.insert(0, "ik_chess")
from real import paths  # noqa
from real.config import Config
from real.twin import Twin
from real.boardlayout import load_model
cfg = Config.load("calib/ik_real_long.json"); tw = Twin(cfg, load_model(cfg.board_model))
cl = tw.mo.cl; pm = cl.pm; d = mujoco.MjData(pm); rb = cl.rb
names = [mujoco.mj_id2name(pm, mujoco.mjtObj.mjOBJ_BODY, b) for b in range(pm.nbody)]
arm_b = [b for b, nm in enumerate(names) if nm and nm.startswith("r0_")]
print("arm bodies + masses (g):", [(names[b].replace("r0_", ""), round(pm.body_mass[b] * 1000)) for b in arm_b])
dof = [pm.jnt_dofadr[mujoco.mj_name2id(pm, mujoco.mjtObj.mjOBJ_JOINT, "r0_" + j)] for j in ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex")]
rows = [json.loads(l) for l in open("calib/main42/touch_pts.fixed.jsonl")]
def tau(q5):
    d.qpos[:] = tw.w.d.qpos
    for a, v in zip(rb["qadr"][:5], q5[:5]):
        d.qpos[a] = v
    d.qvel[:] = 0; mujoco.mj_forward(pm, d)
    return np.array([d.qfrc_bias[i] for i in dof])
T = []
for r in rows:
    t = tau(r["q"]); p = np.array(r["tcp_mm"]); T.append((np.hypot(p[0], p[1] - 38.8), *t))
T = np.array(T); o = np.argsort(T[:, 0])
print(f"reach from the swivel axis {T[o[0], 0]:.0f}-{T[o[-1], 0]:.0f} mm (jaw tip on the board)")
for lab, k in (("nearest", o[0]), ("median", o[len(o) // 2]), ("farthest", o[-1])):
    print(f"  {lab:8s} reach {T[k, 0]:5.0f} mm: |torque| N.m  lift {abs(T[k, 2]):.2f}  elbow {abs(T[k, 3]):.2f}  wrist {abs(T[k, 4]):.2f}")
print(f"  max over the board: lift {np.abs(T[:, 2]).max():.2f} N.m, elbow {np.abs(T[:, 3]).max():.2f} N.m, wrist {np.abs(T[:, 4]).max():.2f} N.m")
te = tau(np.radians([-0.61, 27.42, -0.96, 55.83, -2.44]))
print(f"  e4 grasp pose (tonight's teach): lift {abs(te[1]):.2f}, elbow {abs(te[2]):.2f}, wrist {abs(te[3]):.2f} N.m")
print("joint ranges in the model (deg):", {j: np.round(np.degrees(pm.jnt_range[mujoco.mj_name2id(pm, mujoco.mjtObj.mjOBJ_JOINT, 'r0_' + j)]), 1).tolist() for j in ("shoulder_lift", "elbow_flex")})
