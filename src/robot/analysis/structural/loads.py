"""Interface wrenches on the printed links from MuJoCo (rigid-body dynamics of the long arm, +125/+125).

For link L (upper arm: parent joint shoulder_lift, child joint elbow_flex; forearm: elbow_flex / wrist_flex) the FE model needs
  W_prox : wrench the parent exerts on subtree(L) through the proximal joint (horn side)   = cfrc_int[L]
  W_dist : wrench the link exerts on the child subtree at the distal joint                 = cfrc_int[child]  (the link feels -W_dist)
  F_own  : net own-mass (gravity + inertia) + spring force, from equilibrium: F_own = F_dist - F_prox
all expressed in the PRINT frame of the link (mm, N, N.mm), moments taken about the proximal / distal joint axis points.
Convention check (see `check_convention`): axis component of the joint moment equals qfrc_inverse (armature removed) to 1e-12.
"""
from __future__ import annotations

import xml.etree.ElementTree as ET
from dataclasses import dataclass, field

import os
from pathlib import Path
import mujoco
import numpy as np

from common import ARMS, BODY, G, STALL_NM, SCRATCH, to_print

JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex")
TCP_IN_GRIPPER = "-0.0079 -0.000218121 -0.0981274"
SPRING = dict(k=0.277, L0=70.0, base_body="shoulder", base_pt=(0.0796, -0.0183, -0.0942), arm_body="upper_arm", arm_pt=(-0.058, 0.025, 0.0))
LEADER_HANDLE_FROM_TCP = None


def model_xml(ext):
    """MJCF of an arm with upper-arm / forearm extensions `ext` = (dU, dF) in mm (or one float for both, or a preset name 'long'...); generated
    (dynamics-only, stock meshes, link mass corrected per mm) in the scratch dir when the repo has none."""
    if isinstance(ext, str):
        return ARMS / f"so101_{ext}.xml"
    du, df = (ext, ext) if not isinstance(ext, (tuple, list)) else ext
    nm = f"ext{du:g}" if du == df else f"u{du:g}_f{df:g}"
    for p in (ARMS / f"so101_{nm}.xml", SCRATCH / "models" / f"so101_{nm}.xml"):
        if p.exists():
            return p
    import make_arm
    xml, _ = make_arm.build(du, df, name=nm, out_dir=SCRATCH / "models", dynamics_only=True)
    return xml


def build_model(arm="ext125", payload=0.06, damping=False, camera=True):
    root = ET.fromstring(model_xml(arm).read_text())
    root.find("compiler").set("meshdir", str(ARMS / "assets"))
    if os.environ.get("STRUCT_PLA_MASSES") == "1":          # PLA link masses from hardware/so101_extended_print/masses_pla.json (#136); STRUCT_SLIM_JAWS=1 for the slim fingertips
        import pla_masses
        pla_masses.scale_masses(root, pla_masses.load_masses(slim_jaws=os.environ.get("STRUCT_SLIM_JAWS") == "1"))
    if camera:                                               # the follower's wrist camera (35 g point mass at the hand-eye camera centre): pla_masses.distal_point_masses, the one source; a leader arm passes camera=False
        import pla_masses
        pla_masses.add_distal_point_masses(root)
    for b in root.iter("body"):
        if b.get("name") == "gripper":
            pb = ET.SubElement(b, "body", name="payload", pos=TCP_IN_GRIPPER)
            ET.SubElement(pb, "inertial", pos="0 0 0", mass=str(max(payload, 1e-6)), diaginertia="1e-7 1e-7 1e-7")
    m = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    m.dof_damping[:] = 0; m.dof_frictionloss[:] = 0; m.dof_armature[:] = 0
    m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT | mujoco.mjtDisableBit.mjDSBL_LIMIT   # no self-contact / limit forces in the inverse dynamics
    return m


def _bpt(m, d, body, loc):
    b = m.body(body).id
    return d.xpos[b] + d.xmat[b].reshape(3, 3) @ np.asarray(loc)


def spring_force(m, d, spring=SPRING):
    """Force on the arm anchor (world, N) and the points; zero when slack."""
    pa = _bpt(m, d, spring["arm_body"], spring["arm_pt"]); pb = _bpt(m, d, spring["base_body"], spring["base_pt"])
    v = pb - pa; L = np.linalg.norm(v) * 1000
    T = spring.get("IT", 0.0) + spring["k"] * (L - spring["L0"]) if L > spring["L0"] else 0.0       # IT: initial tension, a step at the pull start (default 0 = the old model)
    return T * v / np.linalg.norm(v), pa, pb, L, T


@dataclass
class State:
    q: dict                      # joint angles (rad): shoulder_pan, shoulder_lift, elbow_flex, wrist_flex
    qd: dict = field(default_factory=dict)
    qdd: dict = field(default_factory=dict)
    spring: bool = False
    tcp_force: np.ndarray | None = None      # world force on the TCP (N), e.g. contact / fault
    handle_force: None = None


def spring_measured():
    """The user's hang-tested CREEYA 1.2 x 12 x 70 (src/robot/arms/spring_measured.json, 2026-12-02): rate, pull start (pin-centre distance) and initial tension."""
    import json
    S = json.loads((Path(__file__).resolve().parents[3] / "robot" / "arms" / "spring_measured.json").read_text())
    return dict(SPRING, k=S["rate_N_per_mm"], L0=S["pull_start_pin_centre_mm"], IT=S["initial_tension_N"])


def spring_for(ext):
    """Spring spec (arm agent): k = 0.277 N/mm at +125/+125, 0.302 at the final +140/+150, 0.306 at +150/+150; same free length and anchors."""
    du, df = (ext, ext) if not isinstance(ext, (tuple, list)) else ext
    s = du + df
    k = 0.277 + (0.302 - 0.277) * (s - 250.0) / 40.0 if s <= 290 else 0.302 + (0.306 - 0.302) * (s - 290.0) / 10.0
    return dict(SPRING, k=k)


def evaluate(m, d, st: State, spring=SPRING):
    """Set the state, run inverse dynamics and return per-link wrenches in the print frames plus joint torques."""
    d.qpos[:] = 0; d.qvel[:] = 0; d.qacc[:] = 0; d.xfrc_applied[:] = 0
    for j in JOINTS:
        a = m.joint(j).qposadr[0]; k = m.joint(j).dofadr[0]
        d.qpos[a] = st.q.get(j, 0.0); d.qvel[k] = st.qd.get(j, 0.0); d.qacc[k] = st.qdd.get(j, 0.0)
    mujoco.mj_forward(m, d)
    d.qacc[:] = 0.0                        # mj_forward overwrote qacc with the actuator-driven one (incl. wrist_roll / gripper dofs): restore the prescribed motion
    for j in JOINTS:
        d.qacc[m.joint(j).dofadr[0]] = st.qdd.get(j, 0.0)
    Fs = None
    if st.spring:
        Fs, pa, pb, L, T = spring_force(m, d, spring)
        ba = m.body(SPRING["arm_body"]).id; bb = m.body(SPRING["base_body"]).id
        for b, F, p in ((ba, Fs, pa), (bb, -Fs, pb)):
            d.xfrc_applied[b, :3] = F
            d.xfrc_applied[b, 3:] = np.cross(p - d.xipos[b], F)          # torque about the body COM (xfrc_applied is at the COM)
    if st.tcp_force is not None:
        b = m.body("gripper").id
        p = d.site_xpos[m.site("gripperframe").id]
        d.xfrc_applied[b, :3] += st.tcp_force
        d.xfrc_applied[b, 3:] += np.cross(p - d.xipos[b], st.tcp_force)
    mujoco.mj_inverse(m, d); mujoco.mj_rnePostConstraint(m, d)
    qext = np.zeros(m.nv)
    for b in range(1, m.nbody):                      # generalised force of the applied (spring / contact) forces: servo torque = qfrc_inverse - qext
        if np.any(d.xfrc_applied[b]):
            mujoco.mj_applyFT(m, d, d.xfrc_applied[b, :3], d.xfrc_applied[b, 3:], d.xipos[b], b, qext)
    out = {"joint_torque": {j: float(d.qfrc_inverse[m.joint(j).dofadr[0]]) for j in JOINTS},
           "servo_torque": {j: float(d.qfrc_inverse[m.joint(j).dofadr[0]] - qext[m.joint(j).dofadr[0]]) for j in JOINTS}}
    out["spring_force_N"] = None if Fs is None else float(np.linalg.norm(Fs)); out["spring_len_mm"] = None if Fs is None else float(L)
    # joint (axis) points
    def jpt(body):
        return d.xanchor[m.body_jntadr[m.body(body).id]].copy()
    def cf_at(body, pt):
        b = m.body(body).id; cf = d.cfrc_int[b]; ref = d.subtree_com[m.body_rootid[b]]
        return cf[3:].copy(), cf[:3] + np.cross(ref - pt, cf[3:])
    links = {"upper": ("upper_arm", "lower_arm"), "fore": ("lower_arm", "wrist")}
    for L, (b, child) in links.items():
        pprox = jpt(b); pdist = jpt(child)
        Fp, Tp = cf_at(b, pprox)                     # parent on subtree(L), about the proximal axis point
        Fc, Tc = cf_at(child, pdist)                 # link on child subtree, about the distal axis point
        # net own wrench acting on the link at its distal point: sum of everything = 0 -> W_own(about pdist) = W_dist_on_child_side ... compute residual
        A, c = to_print(L)
        bb = m.body(b).id; R = d.xmat[bb].reshape(3, 3); o = d.xpos[bb]
        tf = lambda v: A @ (R.T @ v)                                   # vector world -> print (rotation + scale 1000 only for points)
        rot = A / 1000.0
        tfv = lambda v: rot @ (R.T @ v)
        tpt = lambda p: A @ (R.T @ (p - o)) + c
        Pp = tpt(pprox); Pd = tpt(pdist)
        F_prox = tfv(Fp); T_prox = tfv(Tp) * 1000.0            # N.mm
        F_dist_on_link = -tfv(Fc); T_dist_on_link = -tfv(Tc) * 1000.0
        # equilibrium: F_prox + F_dist_on_link + F_own = 0 ; moments about Pp
        F_own = -(F_prox + F_dist_on_link)
        T_dist_about_Pp = T_dist_on_link + np.cross(Pd - Pp, F_dist_on_link)
        T_own_about_Pp = -(T_prox + T_dist_about_Pp)
        # print-frame position of the link's own centre of effect, from the moment balance: r_eff = (F_own x T_own)/|F_own|^2 + Pp (x-line)
        out[L] = dict(P_prox=Pp, P_dist=Pd, F_prox=F_prox, T_prox=T_prox, F_dist=F_dist_on_link, T_dist=T_dist_on_link, F_own=F_own, T_own_about_Pp=T_own_about_Pp,
                      A=A, c=c)
        if Fs is not None and L == "upper":
            out[L]["spring_F_print"] = tfv(Fs); out[L]["spring_P_print"] = tpt(pa)
    out["tcp_world"] = d.site_xpos[m.site("gripperframe").id].copy()
    return out


def static_pose_far(m, d, arm="ext125", z=60.0):
    import kin
    A = kin.load(arm); best = None
    for r in range(300, 700, 10):
        q = kin.solve(A, float(r), z, 60.0)
        if q is not None:
            best = (r, q)
    return best


def check_convention():
    """Axis component of the transported joint moment equals qfrc_inverse for random dynamic states (armature zeroed)."""
    m = build_model(); d = mujoco.MjData(m); rng = np.random.default_rng(1); worst = 0.0
    for _ in range(20):
        st = State(q={j: rng.uniform(-1, 1) for j in JOINTS}, qd={j: rng.uniform(-1, 1) for j in JOINTS}, qdd={j: rng.uniform(-3, 3) for j in JOINTS})
        evaluate(m, d, st)
        for jn, b in (("shoulder_lift", "upper_arm"), ("elbow_flex", "lower_arm"), ("wrist_flex", "wrist")):
            bid = m.body(b).id; jid = m.body_jntadr[bid]; ax = d.xaxis[jid]; pj = d.xanchor[jid]
            cf = d.cfrc_int[bid]; T = cf[:3] + np.cross(d.subtree_com[m.body_rootid[bid]] - pj, cf[3:])
            worst = max(worst, abs(T @ ax - d.qfrc_inverse[m.joint(jn).dofadr[0]]))
    return worst


if __name__ == "__main__":
    print("max |axis moment - qfrc_inverse| =", check_convention())


def urdf_for(ext):
    """Planar-IK URDF of the arm (generated next to the dynamics-only MJCF when the repo has none)."""
    x = model_xml(ext)
    return x.with_suffix(".urdf")
