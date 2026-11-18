#!/usr/bin/env python3
"""Base stability (tipping, walking) and leader-arm gravity load of the arm variants.

  python stability.py --out results/arm_57mm

Follower: at the farthest reachable pose (TCP on the table plane at the arm's max reach r, 60 g king) the arm's weight moment about the pan axis
is computed from the MuJoCo link masses/COMs (all bodies above the base). Dynamic allowance: weight x 2.5 (acceleration of the pick-and-place trajectories
in torques.py stays under ~1.5 g at the COM). Fault case: the shoulder_lift servo stalls (12 V: 2.94 N.m) with the arm at that pose, i.e. the base
must resist stall torque + arm weight moment. Tipping edge = front edge of the base plate; two clamps/bolts at the rear edge.
Leader: static gravity torque on each joint with torque disabled (no payload, same link masses as the follower; the real leader has a handle
and a trigger servo instead of the gripper, comparable mass), compared with what an unpowered STS3215 can hold by gear friction (not published:
measure; we report the torque the gears must hold and the output torque at each joint's gear ratio).
"""
import argparse
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "arms"))
import kin  # noqa: E402
import torques as TQ  # noqa: E402

G = 9.81
STALL = 30 * 0.0980665


def arm_com(arm, q3, payload=0.06, pan=0.0):
    m = TQ.model_with_payload(arm, payload); d = mujoco.MjData(m)
    d.qpos[:] = 0
    for j, v in zip(("shoulder_lift", "elbow_flex", "wrist_flex"), q3):
        d.qpos[m.joint(j).qposadr[0]] = v
    mujoco.mj_forward(m, d)
    pan_x = m.body("shoulder").pos[0] if False else 0.0388353
    mass = 0.0; mom = np.zeros(3)
    for b in range(1, m.nbody):
        if m.body(b).name == "base":
            continue
        mass += m.body_mass[b]; mom += m.body_mass[b] * d.xipos[b]
    com = mom / mass
    base_aabb = None
    return mass, com - np.array([pan_x, 0, 0]), m, d


def farthest_pose(arm, z=60.0):
    A = kin.load(arm)
    best = None
    for r in range(150, 700, 5):
        for tau in (0, 15, 30, 45, 60):
            q = kin.solve(A, float(r), z, float(tau))
            if q is not None:
                best = (r, tau, q)
    return best


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default="results/arm_57mm"); a = ap.parse_args()
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    R = {"follower": {}, "leader": {}}
    for arm in ("stock", "extended", "ext100", "ext125"):
        r, tau, q = farthest_pose(arm)
        mass, com, m, d = arm_com(arm, q)
        W = mass * G
        x_c = com[0]                                       # forward of the pan axis, m (base +x = arm forward)
        Mw = W * x_c                                      # N.m about the pan axis
        # shoulder joint torque (static) for reference
        R["follower"][arm] = dict(r_max_mm=r, tilt=tau, q_deg=np.rad2deg(q).round(1).tolist(), arm_mass_kg=round(mass, 3), com_forward_mm=round(x_c * 1000, 1),
                                  weight_moment_Nm=round(Mw, 2), dynamic_moment_Nm=round(2.5 * Mw, 2), fault_moment_Nm=round(STALL + Mw, 2))
        # leader: gravity torques with no payload at the same pose
        mm = TQ.model_with_payload(arm, 1e-6); dd = mujoco.MjData(mm)
        for j, v in zip(("shoulder_lift", "elbow_flex", "wrist_flex"), q):
            dd.qpos[mm.joint(j).qposadr[0]] = v
        mujoco.mj_forward(mm, dd)
        tau_g = {j: abs(float(dd.qfrc_bias[mm.joint(j).dofadr[0]])) for j in ("shoulder_lift", "elbow_flex", "wrist_flex")}
        hq = (np.pi / 2, -np.pi / 2, 0.0)       # upper arm and forearm both horizontal (worst case for gravity)
        for j, v in zip(("shoulder_lift", "elbow_flex", "wrist_flex"), hq):
            dd.qpos[mm.joint(j).qposadr[0]] = v
        mujoco.mj_forward(mm, dd)
        tau_h = {j: abs(float(dd.qfrc_bias[mm.joint(j).dofadr[0]])) for j in ("shoulder_lift", "elbow_flex", "wrist_flex")}
        R["leader"][arm] = dict(at_max_reach_pose=tau_g, horizontal_stretch=tau_h)
        print(arm, R["follower"][arm], R["leader"][arm], flush=True)
    # base design: plate along the arm 250 x 250 mm, plywood 12 mm ~0.7 kg, pan axis at the centre, clamps at the rear edge
    plate = dict(depth_m=0.25, width_m=0.25, weight_kg=0.7)
    for arm, f in R["follower"].items():
        n_load = 2.5
        W = f["arm_mass_kg"] * G
        xc = f["com_forward_mm"] / 1000
        af = plate["depth_m"] / 2                         # pan axis to the front edge
        M_front_dyn = n_load * W * (xc + af)
        M_front_fault = STALL + W * (xc + af)
        hold = plate["weight_kg"] * G * (plate["depth_m"] / 2)
        L = plate["depth_m"]
        f["clamp_force_dynamic_N_total"] = round(max(0.0, (2.0 * M_front_dyn - hold) / L), 1)     # safety factor 2
        f["clamp_force_fault_N_total"] = round(max(0.0, (1.5 * M_front_fault - hold) / L), 1)     # safety factor 1.5 against a servo stall
        f["tips_free_standing_at_dynamic"] = bool(M_front_dyn > hold)
    R["plate"] = plate
    (out / "stability.json").write_text(json.dumps(R, indent=1))


if __name__ == "__main__":
    main()
