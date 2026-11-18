#!/usr/bin/env python3
"""End-effector error and servo torque trade-offs of the SO-101 variants (numbers behind README.md section 'Trade-offs').

  python tradeoffs.py --out results/arm_choice

Accuracy: the TCP error caused by joint angle errors is |J| times the joint error. Errors per joint: encoder quantisation
(STS3215: 4096 counts / rev = 0.088 deg, so +-0.044 deg) and gear backlash (+-0.5 deg, the figure the official MJCF uses and the
retailer lists as <= 0.5 deg). Worst case = sum of |contribution| over the 5 joints; the pan joint acts at lever arm r.
Torque: gravity torque of the arm (MuJoCo, link masses of the model) plus a payload at the TCP, at the poses that reach
(r, z) on the table plane with the approach axis within 30 deg of vertical, against the STS3215 stall torque (7.4 V: 19.5 kg.cm =
1.91 N.m; 12 V: 30 kg.cm = 2.94 N.m).
"""
import argparse
import json
from pathlib import Path

import mujoco
import numpy as np

import kin

ENC = np.deg2rad(0.088 / 2)
BACKLASH = np.deg2rad(0.5)
STALL = {"7.4V": 19.5 * 0.0980665, "12V": 30 * 0.0980665}
G = 9.81
HERE = Path(__file__).resolve().parent


def tip_error(arm, q, r_mm, tau_deg, joint_err):
    """Worst-case (sum of |.|) and RMS TCP error in mm for per-joint error `joint_err` (rad) on the 3 pitch joints + pan (lever r) + roll (lever 8 mm)."""
    a1, a2, a3, d0, s = arm.planar_chain()
    def tcp(q1, q2, q3):
        E, W, T, d = arm.planar_fk(q1, q2, q3); return T
    base = tcp(*q); J = []
    for i in range(3):
        dq = list(q); dq[i] += 1e-5
        J.append((tcp(*dq) - base) / 1e-5)
    contrib = [np.hypot(*j) * joint_err * 1000 for j in J]            # mm
    contrib.append(r_mm * joint_err)                                    # pan
    contrib.append(8.0 * joint_err)                                     # wrist roll about the approach axis, TCP offset 8 mm
    c = np.array(contrib)
    return float(c.sum()), float(np.sqrt((c ** 2).sum()))


def gravity_torques(arm_name, q3, payload_kg):
    m = mujoco.MjModel.from_xml_path(str(HERE / f"so101_{arm_name}.xml")); d = mujoco.MjData(m)
    d.qpos[:] = 0
    d.qpos[m.joint("shoulder_lift").qposadr[0]] = q3[0]; d.qpos[m.joint("elbow_flex").qposadr[0]] = q3[1]
    d.qpos[m.joint("wrist_flex").qposadr[0]] = q3[2]
    mujoco.mj_forward(m, d)
    tau = d.qfrc_bias.copy()                                            # gravity at zero velocity
    sid = m.site("gripperframe").id
    jacp = np.zeros((3, m.nv)); mujoco.mj_jacSite(m, d, jacp, None, sid)
    tau += jacp.T @ np.array([0, 0, -payload_kg * G]) * -1 * -1         # bias is the torque the joints must supply (+gravity)
    # qfrc_bias = C(q,v)+g(q) is the generalised force that must be balanced; payload adds -J^T f with f = (0,0,-m g)
    tau = d.qfrc_bias - jacp.T @ np.array([0, 0, -payload_kg * G])
    return {j: float(abs(tau[m.joint(j).dofadr[0]])) for j in ("shoulder_lift", "elbow_flex", "wrist_flex")}


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default="results/arm_choice"); ap.add_argument("--arms", nargs="+", default=["stock", "extended", "so6dof"]); ap.add_argument("--rmax", type=int, default=481); a = ap.parse_args()
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    R = {"accuracy": {}, "torque": {}}
    rs = list(range(100, a.rmax, 20)); z = 60.0
    for arm_name in a.arms:
        arm = kin.load(arm_name); acc = []
        for r in rs:
            for tau in (0, 15, 30, 45):
                q = kin.solve(arm, r, z, tau)
                if q is None:
                    continue
                w1, r1 = tip_error(arm, q, r, tau, BACKLASH + ENC)
                w2, r2 = tip_error(arm, q, r, tau, ENC)
                acc.append(dict(r=r, tau=tau, worst_backlash_mm=w1, rms_backlash_mm=r1, worst_enc_mm=w2, rms_enc_mm=r2,
                                q_deg=np.rad2deg(q).round(1).tolist()))
                break      # smallest tilt that reaches
        R["accuracy"][arm_name] = acc
        tq = []
        for r in rs:
            for tau in (0, 15, 30, 45):
                q = kin.solve(arm, r, z, tau)
                if q is None:
                    continue
                for pay in (0.0, 0.060):
                    g = gravity_torques(arm_name, q, pay)
                    tq.append(dict(r=r, tau=tau, payload_kg=pay, **g))
                break
        R["torque"][arm_name] = tq
    (out / ("tradeoffs.json" if a.arms == ["stock", "extended", "so6dof"] else "tradeoffs_" + "_".join(a.arms) + ".json")).write_text(json.dumps(R, indent=1))
    for arm_name in a.arms[:0]:
        print(arm_name)
        for e in R["accuracy"][arm_name]:
            print("  r", e["r"], "tau", e["tau"], "worst(backlash+enc)", round(e["worst_backlash_mm"], 1), "rms", round(e["rms_backlash_mm"], 1), "enc-only worst", round(e["worst_enc_mm"], 2))
        for e in R["torque"][arm_name]:
            if e["payload_kg"] > 0:
                print("  torque r", e["r"], {k: round(e[k], 2) for k in ("shoulder_lift", "elbow_flex", "wrist_flex")})


if __name__ == "__main__":
    main()
