#!/usr/bin/env python3
"""Shoulder gravity spring validated in MuJoCo (spatial tendon with stiffness) for the long arm (+125/+125); same model serves the leader (no payload).

  python src/robot/analysis/spring_validate.py --out results/arm_long

Spring: extension spring between a post on the pan-rotating shoulder part (Rotation_Pitch side) and an eye on the upper-arm plate, both in the arm plane
(the plane through the pan axis perpendicular to the shoulder_lift axis, lateral position of the lift axis):
  base anchor  = lift axis + (-BEHIND, +ABOVE)  in (r forward, z up) at q = 0, pan = 0, body 'shoulder'
  arm anchor   = lift axis + B along the upper-arm axis and C toward its back edge (a printed eye standing off the plate), body 'upper_arm'
  rate K, effective free length L0 (a coil extension spring, 70 mm hook-to-hook free length), preload = L0 stretch at the shortest length.
Outputs: spring.json (anchors in each body's local frame, rates, ranges) and the figures fig_spring_*.png. Checks: holding torque with/without spring over the
board-reaching poses and the full lift range (60 g king; leader = no payload), tendon length/force within the rated range, clearance of the spring path
from every arm collision geom and the board/pieces, servo position tracking with the spring (IK player unaffected).
"""
from __future__ import annotations

import argparse
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
ARMS = HERE.parent / "arms"
sys.path.insert(0, str(ARMS)); sys.path.insert(0, str(HERE))
import kin  # noqa: E402
import torques as TQ  # noqa: E402

BEHIND, ABOVE, B, C = 0.110, 0.040, 0.058, 0.025   # m: base anchor behind/above the lift axis; arm eye B along the upper arm, C off its back edge
K, L0 = 277.0, 0.070                            # N/m, m: rate 0.277 N/mm, hook-to-hook free length 70 mm
ARM = "ext150"                                   # = make_arm preset "long" (+150/+150); --arm ext125 for the +125 variant
TCP_IN_GRIPPER = TQ.TCP_IN_GRIPPER


def base_xml():
    root = ET.fromstring((ARMS / f"so101_{ARM}.xml").read_text())
    root.find("compiler").set("meshdir", str(ARMS / "assets"))
    return root


def anchors():
    m = mujoco.MjModel.from_xml_string(ET.tostring(base_xml(), encoding="unicode")); d = mujoco.MjData(m); mujoco.mj_forward(m, d)
    S = d.xpos[m.body("upper_arm").id].copy()
    Aw = S + np.array([-BEHIND, 0.0, ABOVE]); Bw = S + np.array([-C, 0.0, B])
    loc = lambda body, P: d.xmat[m.body(body).id].reshape(3, 3).T @ (P - d.xpos[m.body(body).id])
    return S, loc("shoulder", Aw), loc("upper_arm", Bw)


def model(spring=True, payload=0.06, probe=False):
    root = base_xml(); S, a_loc, b_loc = anchors()
    if payload > 0:                                   # the FOLLOWER (a leader has no payload and no camera): its wrist camera, pla_masses.distal_point_masses
        import pla_masses
        pla_masses.add_distal_point_masses(root)
    for b in root.iter("body"):
        if b.get("name") == "gripper":
            pb = ET.SubElement(b, "body", name="payload", pos=TCP_IN_GRIPPER)
            ET.SubElement(pb, "inertial", pos="0 0 0", mass=str(max(payload, 1e-6)), diaginertia="1e-7 1e-7 1e-7")
        if b.get("name") == "shoulder":
            ET.SubElement(b, "site", name="spring_base", pos=" ".join(f"{v:.6f}" for v in a_loc), size="0.003", rgba="1 0 0 1")
        if b.get("name") == "upper_arm":
            ET.SubElement(b, "site", name="spring_arm", pos=" ".join(f"{v:.6f}" for v in b_loc), size="0.003", rgba="1 0 0 1")
    tend = ET.SubElement(root, "tendon")
    t = ET.SubElement(tend, "spatial", name="shoulder_spring", stiffness=str(K if spring else 0.0), springlength=f"0 {L0}", width="0.002", rgba="1 0 0 1")
    ET.SubElement(t, "site", site="spring_base"); ET.SubElement(t, "site", site="spring_arm")
    if probe:
        wb = root.find("worldbody")
        pb = ET.SubElement(wb, "body", name="probe", mocap="true", pos="0 0 2")
        ET.SubElement(pb, "geom", type="sphere", size="0.001", contype="0", conaffinity="0", group="5")
    m = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    m.dof_damping[:] = 0; m.dof_frictionloss[:] = 0
    return m


def set_q(m, d, pan, q1, q2, q3):
    d.qpos[:] = 0
    for j, v in zip(("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex"), (pan, q1, q2, q3)):
        d.qpos[m.joint(j).qposadr[0]] = v
    mujoco.mj_forward(m, d)


def hold_torque(m, d, name="shoulder_lift"):
    dof = m.joint(name).dofadr[0]
    return float(d.qfrc_bias[dof] - d.qfrc_passive[dof])


def working_poses():
    A = kin.Arm(ARM_URDF)
    P = []
    for r in range(120, 600, 20):
        for z in (60.0, 160.0):
            q = kin.solve(A, float(r), z, 10.0) or kin.solve(A, float(r), z, 30.0)
            if q:
                P.append((r, z, *q))
    return np.array(P)


def main():
    global ARM_URDF, ARM, K
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default="results/arm_long"); ap.add_argument("--arm", default=ARM); ap.add_argument("--k", type=float, default=0.0, help="N/m; 0 = fit to cancel 50% of the static shoulder torque")
    a = ap.parse_args(); ARM = a.arm
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    ARM_URDF = ARMS / f"so101_{ARM}.urdf"
    S, a_loc, b_loc = anchors()
    if a.k > 0:
        K = a.k
    else:                                   # torque is linear in the rate: fit K so that tau_N + K*s ~ 0.5 tau_N over the board-reaching poses
        K = 1.0; m1 = model(True, 0.06); d1 = mujoco.MjData(m1); mn = model(False, 0.06); dn = mujoco.MjData(mn)
        Pw = working_poses(); s_, tn_ = [], []
        for r_, z_, q1_, q2_, q3_ in Pw:
            set_q(m1, d1, 0.0, q1_, q2_, q3_); set_q(mn, dn, 0.0, q1_, q2_, q3_)
            tn_.append(hold_torque(mn, dn)); s_.append(hold_torque(m1, d1) - tn_[-1])
        s_, tn_ = np.array(s_), np.array(tn_)
        K = float(max(20.0, np.sum(-0.5 * tn_ * s_) / np.sum(s_ * s_)))
        print("fitted K", round(K, 1), "N/m")
    mF = model(True, 0.06); mL = model(True, 1e-6); mN = model(False, 0.06); mNL = model(False, 1e-6)
    dF, dL, dN, dNL = (mujoco.MjData(x) for x in (mF, mL, mN, mNL))
    P = working_poses(); res = {}
    # 1. working poses
    tF, tN, tFL, tNL, Ls, Fs = [], [], [], [], [], []
    for r, z, q1, q2, q3 in P:
        for m, d, lst in ((mF, dF, tF), (mN, dN, tN), (mL, dL, tFL), (mNL, dNL, tNL)):
            set_q(m, d, 0.0, q1, q2, q3); lst.append(hold_torque(m, d))
        L = float(dF.ten_length[0]); Ls.append(L); Fs.append(K * max(L - L0, 0.0))
    tF, tN, tFL, tNL = map(np.array, (tF, tN, tFL, tNL)); q1w = np.rad2deg(P[:, 2])
    res["working_poses"] = dict(n=len(P), q1_deg=[float(q1w.min()), float(q1w.max())], follower=dict(peak_without=float(np.abs(tN).max()), peak_with=float(np.abs(tF).max()), mean_cancel=float(1 - np.abs(tF).mean() / np.abs(tN).mean())),
                                leader=dict(peak_without=float(np.abs(tNL).max()), peak_with=float(np.abs(tFL).max()), mean_cancel=float(1 - np.abs(tFL).mean() / np.abs(tNL).mean())))
    # 2. full lift range for three arm shapes (elbow, wrist): stretched (q2 = -pi/2 - 0), folded, reaching
    q1g = np.deg2rad(np.arange(-100, 101, 5)); fam = {"forearm horizontal (stretch)": (-np.pi / 2, 0.0), "elbow straight (q2=0)": (0.0, 0.0), "forearm hanging (q2=+90)": (np.pi / 2, 0.0)}
    full = {}
    for nm, (q2, q3) in fam.items():
        a1 = []; 
        for q1 in q1g:
            row = []
            for m, d in ((mF, dF), (mN, dN)):
                set_q(m, d, 0.0, q1, q2, q3); row.append(hold_torque(m, d))
            row += [float(dF.ten_length[0]), K * max(float(dF.ten_length[0]) - L0, 0.0)]
            a1.append(row)
        full[nm] = np.array(a1)
    L_all = np.concatenate([v[:, 2] for v in full.values()] + [np.array(Ls)]); F_all = np.concatenate([v[:, 3] for v in full.values()] + [np.array(Fs)])
    # restrict "operating" to board-reaching range; report both
    res["tendon_full_range"] = dict(L_min_mm=float(L_all.min() * 1000), L_max_mm=float(L_all.max() * 1000), F_max_N=float(F_all.max()))
    res["tendon_working"] = dict(L_min_mm=float(np.min(Ls) * 1000), L_max_mm=float(np.max(Ls) * 1000), F_max_N=float(np.max(Fs)))
    # 3. clearance of the spring path (probe along the segment) from every arm collision geom, over poses (pan 0 and a pan of 60 deg)
    mP = model(True, 0.06, probe=True); dP = mujoco.MjData(mP)
    arm_geoms = [g for g in range(mP.ngeom) if mP.geom_contype[g] != 0 or mP.geom_conaffinity[g] != 0 or mP.geom_group[g] == 3]
    probe_g = [g for g in range(mP.ngeom) if mP.geom_group[g] == 5][0]
    mind = 1e9; worst = None; zmin = 1e9
    fromto = np.zeros(6)
    sample_poses = [(0.0, q1, q2, q3) for q1 in np.deg2rad(np.arange(-60, 61, 10)) for (q2, q3) in ((-np.pi / 2, 0.0), (0.0, 0.0), (np.pi / 2, 0.0), (-1.0, 1.2), (-0.41, 1.66), (0.6, 0.9))]
    sample_poses += [(np.deg2rad(60), q1, -0.9, 1.0) for q1 in np.deg2rad(np.arange(-60, 61, 30))]
    for pan, q1, q2, q3 in sample_poses:
        set_q(mP, dP, pan, q1, q2, q3)
        A_ = dP.site_xpos[mP.site("spring_base").id]; B_ = dP.site_xpos[mP.site("spring_arm").id]
        for u in np.linspace(0.05, 0.95, 10):
            pt = A_ + u * (B_ - A_); zmin = min(zmin, pt[2]); dP.mocap_pos[0] = pt; mujoco.mj_forward(mP, dP)
            for g in arm_geoms:
                if g == probe_g:
                    continue
                dist = mujoco.mj_geomDistance(mP, dP, probe_g, g, 0.05, fromto)
                if dist < mind:
                    mind = dist; worst = (mP.geom(g).name or f"geom{g}", mP.body(mP.geom_bodyid[g]).name, float(np.rad2deg(q1)), float(np.rad2deg(q2)))
    res["clearance"] = dict(min_distance_to_arm_geoms_mm=float(mind * 1000), worst=worst, spring_path_min_height_mm=float(zmin * 1000),
                            note="board top 23.5 mm, king top at 57 mm squares 118.5 mm: the path stays above that if min height > 130 mm")
    # 4. servo position control with the spring: track a min-jerk move, compare with/without
    track = {}
    for tag, spring in (("with_spring", True), ("without_spring", False)):
        m = model(spring, 0.06); m.opt.timestep = 0.002
        d = mujoco.MjData(m)
        q_a = np.array([0.0, -0.68, -0.41, 1.66]); q_b = np.array([0.0, 0.6, -0.9, 0.9])
        T = 1.2; err = 0.0; t = 0.0
        for k, nm in enumerate(("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex")):
            d.qpos[m.joint(nm).qposadr[0]] = q_a[k]
        mujoco.mj_forward(m, d)
        for step in range(int(2.5 / m.opt.timestep)):
            s, _, _ = TQ.min_jerk(t, T); q = q_a + (q_b - q_a) * s
            for k, nm in enumerate(("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex")):
                d.ctrl[m.actuator(nm).id] = q[k]
            mujoco.mj_step(m, d); t += m.opt.timestep
            e = max(abs(d.qpos[m.joint(nm).qposadr[0]] - q[k]) for k, nm in enumerate(("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex")))
            err = max(err, e)
        final = {nm: float(abs(d.qpos[m.joint(nm).qposadr[0]] - q_b[k])) for k, nm in enumerate(("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex"))}
        track[tag] = dict(max_tracking_error_deg=float(np.rad2deg(err)), final_error_deg={k: float(np.rad2deg(v)) for k, v in final.items()}, max_shoulder_ctrl_force=float(np.abs(d.actuator_force[m.actuator("shoulder_lift").id])))
    res["servo_tracking"] = track
    res["spec"] = dict(rate_N_per_mm=K / 1000, effective_free_length_mm=L0 * 1000, preload="none needed: spring slack below its 70 mm free length (the arm is then within ~30 deg of vertical); initial tension <= 2 N is fine", max_force_working_N=res["tendon_working"]["F_max_N"],
                       base_anchor_local_shoulder_body_m=a_loc.tolist(), arm_anchor_local_upper_arm_body_m=b_loc.tolist(),
                       base_anchor_from_lift_axis_mm=dict(behind=BEHIND * 1000, above=ABOVE * 1000), arm_anchor_along_upper_arm_mm=B * 1000, lift_axis_world_m=S.tolist())
    (out / "spring.json").write_text(json.dumps(res, indent=1))
    print(json.dumps({k: v for k, v in res.items() if k != "spec"}, indent=1)[:2500])
    # figures
    fig, axs = plt.subplots(1, 3, figsize=(17, 5.2))
    ax = axs[0]
    ax.scatter(q1w, np.abs(tN), c="tab:red", label="no spring (follower, 60 g king)"); ax.scatter(q1w, np.abs(tF), c="tab:green", label="with spring")
    ax.scatter(q1w, np.abs(tNL), c="tab:red", marker="x", label="no spring (leader, no payload)"); ax.scatter(q1w, np.abs(tFL), c="tab:green", marker="x", label="with spring (leader)")
    ax.plot(np.sort(q1w), 0.5 * np.abs(tN)[np.argsort(q1w)], "k:", label="50% target")
    ax.axhline(2.94, color="purple", ls="--"); ax.text(q1w.min(), 2.98, "12 V stall 2.94", fontsize=8, color="purple")
    ax.set_xlabel("shoulder_lift angle over the board-reaching poses, deg"); ax.set_ylabel("static holding torque, N.m"); ax.legend(fontsize=7); ax.grid(True, lw=0.3); ax.set_title("Torque at the shoulder, board-reaching poses")
    ax = axs[1]
    for nm, arr in full.items():
        ax.plot(np.rad2deg(q1g), np.abs(arr[:, 0]), "--", label=nm + ", with spring"); ax.plot(np.rad2deg(q1g), np.abs(arr[:, 1]), ":", color="0.4")
    ax.set_xlabel("shoulder_lift, deg (dotted = no spring)"); ax.set_ylabel("N.m"); ax.legend(fontsize=7); ax.grid(True, lw=0.3); ax.set_title("Full lift range, three arm shapes")
    ax = axs[2]
    for nm, arr in full.items():
        ax.plot(np.rad2deg(q1g), arr[:, 2] * 1000, label=nm)
    ax.axhline(L0 * 1000, color="k", ls=":"); ax.set_xlabel("shoulder_lift, deg"); ax.set_ylabel("spring length, mm (free length 70 mm)"); ax.grid(True, lw=0.3); ax.legend(fontsize=7)
    ax.set_title(f"Extension over the full range: {res['tendon_full_range']['L_min_mm']:.0f}-{res['tendon_full_range']['L_max_mm']:.0f} mm, <= {res['tendon_full_range']['F_max_N']:.0f} N")
    fig.savefig(out / "fig_spring_torque.png", dpi=100, bbox_inches="tight"); plt.close(fig)


if __name__ == "__main__":
    main()
