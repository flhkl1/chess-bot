import sys, numpy as np, mujoco
sys.path.insert(0, "ik_chess")
from real import paths  # noqa
from real.config import Config
from real.twin import Twin
from real.boardlayout import load_model
cfg = Config.load("calib/ik_real_long.json"); tw = Twin(cfg, load_model(cfg.board_model))
pm = tw.mo.cl.pm; d = mujoco.MjData(pm); d.qpos[:] = tw.w.d.qpos; rb = tw.mo.cl.rb
j = mujoco.mj_name2id(pm, mujoco.mjtObj.mjOBJ_JOINT, "r0_shoulder_lift")
print("shoulder_lift stiffness", pm.jnt_stiffness[j], "springref", pm.qpos_spring[pm.jnt_qposadr[j]], "damping", pm.dof_damping[pm.jnt_dofadr[j]])
print("tendons", pm.ntendon, [mujoco.mj_id2name(pm, mujoco.mjtObj.mjOBJ_TENDON, t) for t in range(pm.ntendon)][:5], "stiffness", pm.tendon_stiffness[:pm.ntendon].tolist()[:5])
q = np.radians([3.5, 26.9, -1.0, 56.3, 2.2])
for a, v in zip(rb["qadr"][:5], q):
    d.qpos[a] = v
mujoco.mj_forward(pm, d)
dof = pm.jnt_dofadr[j]
print("d4 hold: gravity (bias) on lift", round(d.qfrc_bias[dof], 3), "N.m; passive (spring)", round(d.qfrc_passive[dof], 3), "N.m; servo holds", round(d.qfrc_bias[dof] - d.qfrc_passive[dof], 3))
sm = tw.sag
print("sag model holds:", np.round(sm.gravity_torque(q), 3).tolist())
