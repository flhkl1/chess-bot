#!/usr/bin/env python3
"""Numbers from the operator trajectories and their replays: joint-angle identity, TCP scale factor, soft-limit margin, leader handling effort without a spring,
leader height above its own base plane.  -> results/leader_stock/ops_<case>.json (+ ops_<case>.npz for the plots)"""
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import common  # noqa: E402
import kin_tools as K  # noqa: E402

OUT = common.REPO / "results" / "leader_stock"


def gravity_torque(arm, q5):
    """Joint torques (N m) needed to hold the arm still in `q5` (gravity only; the two-finger gripper of the model stands in for the leader's handle)."""
    for a, v in zip(arm.qa[:5], q5):
        arm.d.qpos[a] = v
    arm.d.qvel[:] = 0
    mujoco.mj_forward(arm.m, arm.d)
    return np.array([arm.d.qfrc_bias[arm.m.joint(n).dofadr[0]] for n in common.ARM_JOINTS])


def hand_force(arm, q5, tau):
    """Smallest force (N) at the TCP that holds the arm: F = pinv(J^T) tau (3 translational DOF); the pan axis is excluded (gravity has no pan torque)."""
    J = arm.jac(q5)[:, 1:4]
    F = np.linalg.pinv(J.T) @ tau[1:4]
    return float(np.linalg.norm(F))


def case(name):
    st, lg = K.stock(), K.long_arm()
    d = np.load(OUT / f"replay_{name}_nominal.npz")
    ql, qf, qa = d["q_leader"], d["q_follower_cmd"], d["q_follower"]
    n = len(qf) - 1
    qa = qa[:n]
    ql, qf = ql[1:1 + n], qf[1:1 + n]
    di = np.degrees(np.abs(qf - ql))            # leader angle vs the angle the follower is told (the teleop chain only)
    track = np.degrees(np.abs(qa[:, :5] - qf[:, :5]))      # servo tracking of the follower (physics)
    step = 2
    idx = np.arange(0, n, step)
    Pl = np.array([st.rel(q[:5]) for q in ql[idx]])        # leader (stock) TCP
    Pf = np.array([lg.rel(q[:5]) for q in qa[idx]])         # follower (long) TCP, from the angles it actually reached
    rl = np.linalg.norm(Pl[:, :2], axis=1); rf = np.linalg.norm(Pf[:, :2], axis=1)
    ok = rl > 0.06
    tau_s = np.array([gravity_torque(st, q[:5]) for q in ql[idx]]); tau_l = np.array([gravity_torque(lg, q[:5]) for q in ql[idx]])
    F_s = np.array([hand_force(st, q[:5], t) for q, t in zip(ql[idx], tau_s)]); F_l = np.array([hand_force(lg, q[:5], t) for q, t in zip(ql[idx], tau_l)])
    # lowest points of the leader relative to the plane of its own base (z = 0 at the base's bottom plane in the MJCF; the follower's table is z = -5.5 mm)
    low = []
    for q in ql[idx]:
        st.fk(q[:5])
        low.append(min(st.d.xpos[st.m.body(b).id][2] for b in ("wrist", "gripper")))
    low = np.array(low)
    res = dict(
        case=name, ticks=int(n),
        leader_to_follower_cmd_max_abs_deg=[float(x) for x in di.max(0)], leader_to_follower_cmd_mean_abs_deg=[float(x) for x in di.mean(0)],
        follower_servo_tracking_max_deg=[float(x) for x in track.max(0)],
        follower_servo_tracking_p95_deg=[float(np.percentile(track[:, i], 95)) for i in range(5)],
        radial_scale_follower_over_leader=dict(median=float(np.median(rf[ok] / rl[ok])), p5=float(np.percentile(rf[ok] / rl[ok], 5)), p95=float(np.percentile(rf[ok] / rl[ok], 95))),
        leader_radial_mm=[float(rl.min() * 1000), float(rl.max() * 1000)], follower_radial_mm=[float(rf.min() * 1000), float(rf.max() * 1000)],
        leader_tcp_z_mm_min=float(Pl[:, 2].min() * 1000), follower_tcp_z_mm_min=float(Pf[:, 2].min() * 1000),
        wrist_or_gripper_body_z_mm_min_leader=float(low.min() * 1000),
        lift_deg_min=float(np.degrees(ql[:, 1].min())), lift_margin_to_soft_limit_deg=float(np.degrees(ql[:, 1].min() - common.LIFT_SOFT_LIMIT_RAD)),
        frames_lift_below_soft_limit=int(np.sum(ql[:, 1] < common.LIFT_SOFT_LIMIT_RAD)),
        joint_range_deg={j: [float(np.degrees(ql[:, i].min())), float(np.degrees(ql[:, i].max()))] for i, j in enumerate(common.ARM_JOINTS)},
        gravity_torque_stock_leader_Nm_max=[float(x) for x in np.abs(tau_s).max(0)], gravity_torque_long_leader_Nm_max=[float(x) for x in np.abs(tau_l).max(0)],
        hand_force_stock_leader_N=dict(max=float(F_s.max()), median=float(np.median(F_s))), hand_force_long_leader_N=dict(max=float(F_l.max()), median=float(np.median(F_l))),
    )
    json.dump(res, open(OUT / f"ops_{name}.json", "w"), indent=1)
    np.savez_compressed(OUT / f"ops_{name}.npz", t=idx * float(d["dt"]), ql=ql[idx], qa=qa[idx], Pl=Pl, Pf=Pf, tau_s=tau_s, tau_l=tau_l, F_s=F_s, F_l=F_l, low=low)
    print(json.dumps(res, indent=1))


if __name__ == "__main__":
    for c in sys.argv[1:]:
        case(c)
