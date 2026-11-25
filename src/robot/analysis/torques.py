#!/usr/bin/env python3
"""Servo torques along pick-and-place trajectories with MuJoCo inverse dynamics (gravity + 60 g king + accelerations).

  python torques.py --arm ext125 --square 57 --d 70 --out results/arm_57mm

Trajectory model (the IK player's own trajectories are not available): for a pair of squares the TCP visits
above-source (transport height) -> grasp height -> above-source -> above-destination -> grasp height -> above-destination. Each waypoint is
solved with the planar IK (smallest tilt that reaches it, <= 60 deg; the transport height is lowered if unreachable), segments are minimum-jerk in joint
space with duration T = max(0.5 s, 1.875 * max|dq| / w) where w is the peak joint speed (1 rad/s relaxed, 2 rad/s fast). Torques = mj_inverse of the model
with the 60 g payload body at the TCP (carried between the two grasp waypoints); servo damping and friction are zeroed, because they model the
servo itself, and a 10% margin is added for gear friction. Compared with the STS3215 12 V stall torque 30 kg.cm = 2.94 N.m.
"""
from __future__ import annotations

import argparse
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "arms"))
import kin  # noqa: E402

ARMS = Path(__file__).resolve().parents[1] / "arms"
STALL = {"12V": 30 * 0.0980665, "7.4V": 19.5 * 0.0980665}
JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex")
TCP_IN_GRIPPER = "-0.0079 -0.000218121 -0.0981274"


def model_with_payload(arm: str, payload_kg: float):
    root = ET.fromstring((ARMS / f"so101_{arm}.xml").read_text())
    root.find("compiler").set("meshdir", str(ARMS / "assets"))
    import pla_masses                                   # the follower's wrist camera: the one source (pla_masses.distal_point_masses)
    pla_masses.add_distal_point_masses(root)
    for b in root.iter("body"):
        if b.get("name") == "gripper":
            pb = ET.SubElement(b, "body", name="payload", pos=TCP_IN_GRIPPER)
            ET.SubElement(pb, "inertial", pos="0 0 0", mass=str(max(payload_kg, 1e-6)), diaginertia="1e-7 1e-7 1e-7")
    m = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    m.dof_damping[:] = 0; m.dof_frictionloss[:] = 0
    return m


def min_jerk(t, T):
    u = np.clip(t / T, 0, 1)
    s = 10 * u**3 - 15 * u**4 + 6 * u**5
    v = (30 * u**2 - 60 * u**3 + 30 * u**4) / T
    a = (60 * u - 180 * u**2 + 120 * u**3) / T**2
    return s, v, a


def solve_wp(A, r_mm, z_mm, tau_max=60):
    for tau in sorted(np.arange(-tau_max, tau_max + 1e-9, 5.0), key=abs):
        q = kin.solve(A, r_mm, z_mm, tau)
        if q is not None:
            return q, tau
    return None, None


def traj_for_pair(arm, A, s, d, src, dst, w, payload, riser=0.0):
    sc = s / 57.0
    hk = 1.67 * s
    g = 23.5 + 0.65 * hk - riser; z_t_goal = 23.5 + 1.3 * hk + 15 - riser
    pan = np.array([0.0, -(4 * s + d)])
    def pq(sq, z):
        p = np.array([(sq[0] - 3.5) * s, (sq[1] - 3.5) * s]); v = p - pan
        return np.hypot(*v), np.arctan2(-v[0], v[1])
    wps = []
    for (sq, kind) in ((src, "pick"), (dst, "place")):
        r, ang = pq(sq, 0)
        z_t = z_t_goal
        while z_t > g + 5:
            q, tau = solve_wp(A, r, z_t)
            if q is not None:
                break
            z_t -= 10
        qg, _ = solve_wp(A, r, g)
        if q is None or qg is None:
            return None
        wps += [(ang, q, False), (ang, qg, kind == "place" and False), (ang, q, kind == "place" and False)]
    # flags: payload carried after the pick grasp until the place grasp
    carried = [False, False, True, True, True, False][:6]
    pts = [np.array([a, *q]) for a, q, _ in wps]
    return pts, carried


def inverse_dynamics(arm, pts, carried, w, dt=0.01, payload_kg=0.06):
    m0 = model_with_payload(arm, 1e-6); m1 = model_with_payload(arm, payload_kg)
    adr = [m0.joint(j).qposadr[0] for j in JOINTS]; dof = [m0.joint(j).dofadr[0] for j in JOINTS]
    datas = [mujoco.MjData(m0), mujoco.MjData(m1)]
    peaks = {j: 0.0 for j in JOINTS}; sq = {j: 0.0 for j in JOINTS}; n = 0; worst = {}
    series = {j: [] for j in JOINTS}
    for k in range(len(pts) - 1):
        q0, q1 = pts[k], pts[k + 1]
        dq = np.abs(q1 - q0).max()
        if dq < 1e-6:
            continue
        T = max(0.5, 1.875 * dq / w)
        m, dd = (m1, datas[1]) if carried[k] and carried[k + 1] else (m0, datas[0])
        # payload present for the whole segment only when both ends carried; the grasp->lift segments use the nearer state
        if carried[k] != carried[k + 1]:
            m, dd = (m1, datas[1]) if carried[k + 1] else (m0, datas[0])
        for t in np.arange(0, T + dt, dt):
            s, v, a = min_jerk(t, T)
            q = q0 + (q1 - q0) * s; qd = (q1 - q0) * v; qdd = (q1 - q0) * a
            dd.qpos[:] = 0; dd.qvel[:] = 0; dd.qacc[:] = 0
            for i, ad in enumerate(adr):
                dd.qpos[ad] = q[i]; dd.qvel[dof[i]] = qd[i]; dd.qacc[dof[i]] = qdd[i]
            mujoco.mj_inverse(m, dd)
            for i, j in enumerate(JOINTS):
                tau = abs(dd.qfrc_inverse[dof[i]]) * 1.1
                series[j].append(tau); sq[j] += tau**2
                if tau > peaks[j]:
                    peaks[j] = tau; worst[j] = dict(q_deg=np.rad2deg(q).round(1).tolist(), carried=bool(carried[k]))
            n += 1
    return peaks, {j: float(np.sqrt(sq[j] / max(n, 1))) for j in JOINTS}, worst, series


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--arm", required=True); ap.add_argument("--square", type=float, default=57.0)
    ap.add_argument("--d", type=float, default=70.0); ap.add_argument("--riser", type=float, default=0.0); ap.add_argument("--tag", default=""); ap.add_argument("--out", default="results/arm_57mm")
    a = ap.parse_args()
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    A = kin.load(a.arm)
    pairs = [((0, 0), (7, 7)), ((3, 7), (4, 0)), ((7, 7), (0, 7)), ((3, 6), (3, 2)), ((0, 7), (7, 7)), ((4, 7), (4, 3))]
    R = {"arm": a.arm, "square": a.square, "d": a.d, "stall_12V": STALL["12V"], "speeds": {}}
    for w in (1.0, 2.0):
        agg = {j: dict(peak=0.0, rms=0.0) for j in JOINTS}; worst = {}; ok = 0; series_keep = None
        for src, dst in pairs:
            t = traj_for_pair(a.arm, A, a.square, a.d, src, dst, w, 0.06, a.riser)
            if t is None:
                continue
            pk, rms, wr, ser = inverse_dynamics(a.arm, *t, w)
            ok += 1
            for j in JOINTS:
                if pk[j] > agg[j]["peak"]:
                    agg[j]["peak"] = pk[j]; worst[j] = dict(pair=[src, dst], **wr[j])
                agg[j]["rms"] = max(agg[j]["rms"], rms[j])
            if series_keep is None:
                series_keep = {j: ser[j][::5] for j in JOINTS}
        for j in JOINTS:
            agg[j]["sf_12V_stall"] = STALL["12V"] / agg[j]["peak"] if agg[j]["peak"] else None
            agg[j]["sf_7p4V_stall"] = STALL["7.4V"] / agg[j]["peak"] if agg[j]["peak"] else None
        R["speeds"][str(w)] = dict(joints=agg, worst=worst, pairs_ok=ok, series=series_keep)
        print(a.arm, "w", w, "pairs ok", ok, {j: (round(agg[j]["peak"], 2), round(agg[j]["rms"], 2)) for j in JOINTS}, flush=True)
    (out / f"torques_{a.arm}_{int(a.square)}{a.tag}.json").write_text(json.dumps(R))


if __name__ == "__main__":
    main()
