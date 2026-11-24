"""Power-off fall of the long arm on the raised rail carriage (docs/SIMUL_RAIL.md section 6c; issue #202): what hits what, with what impulse, and what the base (the carriage) feels.
Built on ik_chess.restpose (the #113 power-off tool): full IK scene (board, real-size pieces, trays, table), long arm, base 60 mm above the table (the carriage stack), actuators off, shoulder spring on,
joint friction 0 and the model's. Every contact between the arm and the rest of the scene is logged: first contact time, the arm body and the thing hit, approach speed along the contact normal, and the normal IMPULSE
(integral of the contact normal force; robust, unlike the peak force which depends on the soft-contact solver). The base wrench is the wrench of the arm on its base about the pan axis (shoulder cfrc_int).
Poses: farthest holdable reach (simul_hop.find_far; the earlier far_q pose is not holdable), the highest holdable pose (largest drop), carry (TCP about 0.3 m out, 0.12 m up), rest (the anti-tip rest pose). 100 g is NOT added (the sim pieces are on the board).
  python simul_fall.py OUT.json [--riser 0.060]       (single core; run through dibs)"""
import argparse
import json
import sys
from pathlib import Path

import chess
import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ik_chess"))
sys.path.insert(0, str(ROOT / "src" / "robot" / "analysis" / "structural"))
from ik_chess import restpose as R  # noqa: E402
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402


def build(riser):
    gap = R.gap_for(25.0, 57.0)
    L = layout_for(0.057, "long", near_gap=gap, border=0.025, two_robots=False).with_(arm_raise=riser)
    w = SimWorld(L, seed=3, arm="long")
    w.setup(chess.Board())
    return w


def fall(w, geo, spring, q, friction, T=2.5):
    m = w.m
    m2 = mujoco.MjModel.from_binary_path(R._dump(m))
    m2.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_ACTUATION)
    rb = w.meta["robots"][0]
    m2.jnt_range[m2.joint(rb["prefix"] + "shoulder_lift").id, 0] = R.LIFT_HARD
    m2.dof_frictionloss[:] = m.dof_frictionloss * friction
    d2 = mujoco.MjData(m2)
    d2.qpos[:] = w.d.qpos
    for a, v in zip(rb["qadr"], q):
        d2.qpos[a] = v
    mujoco.mj_forward(m2, d2)
    qa, va = rb["qadr"][1], rb["vadr"][1]
    sh = None
    for b in range(m2.nbody):
        if m2.body(b).name.endswith("shoulder"):
            sh = b; break
    pan_j = m2.joint(rb["prefix"] + "shoulder_pan").id
    O = d2.xanchor[pan_j].copy()
    cls = geo.cls
    n = int(T / m2.opt.timestep)
    first = None; imp = {}; fmax = {}; peak_pre = dict(M=0.0, F=0.0); peak_post = dict(M=0.0, F=0.0); vel = np.zeros(6)
    for s in range(n):
        d2.qfrc_applied[va] = spring.torque(d2.qpos[qa])
        mujoco.mj_step(m2, d2)
        f6 = np.zeros(6)
        for i in range(d2.ncon):
            c = d2.contact[i]
            g1, g2 = c.geom1, c.geom2
            a1, a2 = cls[g1], cls[g2]
            if a1 == "robot0" and a2 != "robot0":
                ga, gb_, other = g1, g2, a2
            elif a2 == "robot0" and a1 != "robot0":
                ga, gb_, other = g2, g1, a1
            else:
                continue
            mujoco.mj_contactForce(m2, d2, i, f6)
            fn = float(f6[0])
            key = (m2.body(m2.geom_bodyid[ga]).name.replace(rb["prefix"], ""), other)
            imp[key] = imp.get(key, 0.0) + fn * m2.opt.timestep
            fmax[key] = max(fmax.get(key, 0.0), fn)
            if first is None:
                mujoco.mj_objectVelocity(m2, d2, mujoco.mjtObj.mjOBJ_GEOM, ga, vel, 0)
                nrm = c.frame[:3]
                first = dict(t=round(float(d2.time), 3), arm_body=key[0], hit=other, approach_speed_m_s=round(abs(float(vel[3:] @ nrm)), 2), speed_m_s=round(float(np.linalg.norm(vel[3:])), 2))
        if s % 5 == 0:
            mujoco.mj_rnePostConstraint(m2, d2)
            cf = d2.cfrc_int[sh]; ref = d2.subtree_com[m2.body_rootid[sh]]
            F = -cf[3:]; M = -(cf[:3] + np.cross(ref - O, cf[3:]))
            tgt = peak_pre if first is None else peak_post
            tgt["M"] = max(tgt["M"], float(np.hypot(M[0], M[1]))); tgt["F"] = max(tgt["F"], float(np.hypot(F[0], F[1])))
    qend = np.array([d2.qpos[a] for a in rb["qadr"]])
    return dict(first_contact=first, impulse_Ns={f"{k[0]} -> {k[1]}": round(v, 4) for k, v in sorted(imp.items(), key=lambda kv: -kv[1])[:8]},
                peak_normal_force_N={f"{k[0]} -> {k[1]}": round(v, 1) for k, v in sorted(fmax.items(), key=lambda kv: -kv[1])[:5]},
                base_wrench_before_contact=dict(Mh_Nm=round(peak_pre["M"], 2), Fh_N=round(peak_pre["F"], 1)),
                base_wrench_after_contact=dict(Mh_Nm=round(peak_post["M"], 2), Fh_N=round(peak_post["F"], 1)),
                moved_deg=round(float(np.rad2deg(np.abs(qend - np.asarray(q))[:5].max())), 1))


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("out"); ap.add_argument("--riser", type=float, default=0.060)
    a = ap.parse_args()
    import stability_whole as sw
    w = build(a.riser)
    geo, spring = R.Geo(w), R.Spring("long")
    import simul_hop as H
    arm = sw.Arm(0.10, ext=(140.0, 150.0))
    r_far, far = H.find_far(arm, z_max=0.15)
    best_hi = None
    for lift in np.deg2rad(np.arange(-40, 100, 5)):
        for el in np.deg2rad(np.arange(-100, 100, 5)):
            for wr in np.deg2rad(np.arange(-100, 100, 10)):
                q4 = np.array([0.0, lift, el, wr]); F_, M_, tau_, p_ = arm.eval(q4)
                if np.any(np.abs(tau_) > sw.TAU) or not arm.link_z_ok():
                    continue
                if best_hi is None or p_[2] > best_hi[0]:
                    best_hi = (p_[2], q4)
    poses = {"far reach (farthest holdable, TCP <= 0.15 m up)": np.r_[far, 0.0, 0.3], "highest holdable pose": np.r_[best_hi[1], 0.0, 0.3], "carry (TCP ~0.3 m out)": np.deg2rad([0.0, 10.0, 60.0, -50.0, 0.0, 17.0]), "rest": np.r_[np.deg2rad([-110.0, 14.0, 87.0, -83.0]), 0.0, 0.3]}
    res = {"riser_m": a.riser, "poses_deg": {k: np.rad2deg(v).round(1).tolist() for k, v in poses.items()}, "cases": {}}
    for name, q in poses.items():
        R.set_poses(w, [q])
        for fr in (0.0, 1.0):
            r = fall(w, geo, spring, q, fr)
            res["cases"][f"{name} / friction {fr:g}"] = r
            print(name, fr, json.dumps(r), flush=True)
    Path(a.out).write_text(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
