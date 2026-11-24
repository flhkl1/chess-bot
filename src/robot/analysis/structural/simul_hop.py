"""Dynamic check of the long arm on the moving carriage (docs/SIMUL_RAIL.md section 6b; issue #202).
The carriage is a 1-DOF mass on the belt (spring k_belt, damper) following a trapezoid reference; the arm runs in the carriage frame under a pseudo-gravity g_eff = g - a(t) (the exact inertial
force of a frame accelerating with a(t)); the carriage acceleration is closed on the arm's reaction force (previous step), so belt springiness, residual vibration and the arm's reaction on the carriage are in.
Servos = PD around the reference pose with the gravity/spring hold torque as feed-forward, torque clipped at the 2.94 N.m stall (ASSUMPTION: Kp 20 N.m/rad, Kd 1 N.m.s/rad; the real servo P/D are firmware values).
Cases: parked arm (rest pose of docs/ANTI_TIP.md), carry pose (TCP about 0.3 m out, about 0.12 m up, 100 g piece), far pose (the farthest pose the servos can hold, 100 g); pan 0 (arm along the rail) and 90 degrees (arm across it);
profiles: hop 0.52 m at a = 0.5 / 1 / 2 m/s2 (vmax 0.5 m/s) and an emergency stop (5 m/s2) from 0.5 m/s.
Outputs per case: peak and RMS TCP acceleration in the world frame, TCP deflection relative to the carriage (mm), residual carriage vibration after the stop (mm), peak base wrench, peak joint torque (saturation flag), belt force.
  python simul_hop.py OUT.json     (single core, about 1 minute; run through dibs)
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import stability_whole as sw                      # noqa: E402

EXT = (140.0, 150.0)
G = 9.81
KP, KD = 20.0, 1.0
TAU = sw.TAU
M_CARRIAGE = 3.0                                  # ASSUMED carriage + plate + base frame + trays
K_BELT, ZETA = 2.4e4, 0.3                         # N/m: minimum 4EA/L of the 4.15 m belt with the ASSUMED EA = 25 kN; damping ratio of the belt/carriage mode
F_DRIVE_MAX = 60.0                                # N (stepper at 20T pulley holds about 90 N; kept below)
PICK = 0.10


def trapezoid(dist, a, v):
    """(t_end, x(t), v(t), a(t)) of a trapezoid move."""
    if dist >= v * v / a:
        ta, tc = v / a, dist / v - v / a
    else:
        v = np.sqrt(dist * a); ta, tc = v / a, 0.0
    T = 2 * ta + tc

    def f(t):
        if t < 0:
            return 0.0, 0.0, 0.0
        if t < ta:
            return 0.5 * a * t * t, a * t, a
        if t < ta + tc:
            return 0.5 * a * ta * ta + v * (t - ta), v, 0.0
        if t < T:
            s = T - t
            return dist - 0.5 * a * s * s, a * s, -a
        return dist, 0.0, 0.0
    return T, f


def estop(v0, a, dist_total=0.6):
    """Cruise at v0, then the emergency stop at -a from t = 0.3 s."""
    t0 = 0.3

    def f(t):
        if t < t0:
            return v0 * t, v0, 0.0
        s = min(t - t0, v0 / a)
        x = v0 * t0 + v0 * s - 0.5 * a * s * s
        if t - t0 >= v0 / a:
            return x, 0.0, 0.0
        return x, v0 - a * s, -a
    return t0 + v0 / a, f


def find_carry_pose(arm, r_target=0.30, z_target=0.12):
    best = None
    for lift in np.deg2rad(np.arange(-40, 80, 5)):
        for el in np.deg2rad(np.arange(0, 100, 5)):
            for wr in np.deg2rad(np.arange(-100, 20, 5)):
                q = np.array([0.0, lift, el, wr])
                F, M, tau, p = arm.eval(q)
                if np.any(np.abs(tau) > TAU) or not arm.link_z_ok():
                    continue
                rel = p - arm.O
                c = (np.hypot(rel[0], rel[1]) - r_target) ** 2 + (p[2] - (arm.O[2] - 0.0624 + z_target)) ** 2
                if best is None or c < best[0]:
                    best = (c, q)
    return best[1]


def find_far(arm, z_max=0.15):
    """Farthest HOLDABLE pose (all four servos within the stall torque with the 100 g piece), TCP at most z_max above the base plane: sw.far_q is a pose the servos cannot hold (it needs the arm at full stretch)."""
    best = None
    for lift in np.deg2rad(np.arange(-40, 100, 4)):
        for el in np.deg2rad(np.arange(-100, 100, 4)):
            for wr in np.deg2rad(np.arange(-100, 100, 5)):
                q = np.array([0.0, lift, el, wr])
                F, M, tau, p = arm.eval(q)
                if np.any(np.abs(tau) > TAU) or not arm.link_z_ok():
                    continue
                rel = p - arm.O
                if rel[2] > z_max:
                    continue
                r = float(np.hypot(rel[0], rel[1]))
                if best is None or r > best[0]:
                    best = (r, q)
    return best


def run(arm, q_ref, pan, prof, T_end, label):
    m, d = arm.m, arm.d
    m.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_ACTUATION)                               # the MJCF's own position actuators (ctrl 0) must not act: the servo is the PD below
    others = np.array([i for i in range(m.nv) if i not in arm.dof])
    m.dof_armature[others] = 0.02                                                                  # reflected servo inertia of the roll and jaw servos (as the other joints)
    q0 = q_ref.copy(); q0[0] = pan
    arm.eval(q0)
    tau_ff = arm.eval(q0)[2]
    d.qpos[:] = 0; d.qvel[:] = 0
    d.qpos[arm.qadr] = q0
    mujoco.mj_forward(m, d)
    p0 = d.site_xpos[arm.sid].copy()
    c = 2 * ZETA * np.sqrt(K_BELT * M_CARRIAGE)
    x = 0.0; v = float(prof(0.0)[1]); Fx_arm = 0.0                                                # the e-stop profile starts at cruise speed: the carriage starts with it
    prev_v = np.zeros(3)
    dt = m.opt.timestep
    n = int(T_end / dt)
    tcp_acc, tcp_def, mom, tqs, belt, xs, Mh, Fh = [], [], [], [], [], [], [], []
    for i in range(n):
        t = i * dt
        xr, vr, ar = prof(t)
        Fb = float(np.clip(K_BELT * (xr - x) + c * (vr - v), -F_DRIVE_MAX, F_DRIVE_MAX))
        a_c = (Fb + Fx_arm) / M_CARRIAGE                                   # Fx_arm: force of the arm on the carriage (previous step)
        v += a_c * dt; x += v * dt
        m.opt.gravity[:] = [-a_c, 0.0, -G]                                 # frame accelerating by +a_c along x: pseudo force -m a_c
        tau = np.clip(tau_ff + KP * (q0 - d.qpos[arm.qadr]) - KD * d.qvel[arm.dof], -TAU, TAU)
        d.xfrc_applied[:] = 0; d.qfrc_applied[:] = 0
        arm._spring()
        d.qfrc_applied[arm.dof] = tau
        d.qfrc_applied[others] = -5.0 * d.qpos[others] - 0.3 * d.qvel[others]                  # wrist roll and jaw held at their reference (0) by a stiff PD, as the real servos do
        mujoco.mj_step(m, d)
        mujoco.mj_forward(m, d); mujoco.mj_rnePostConstraint(m, d)
        cf = d.cfrc_int[arm.sh]; ref = d.subtree_com[m.body_rootid[arm.sh]]
        F = -cf[3:]; M = -(cf[:3] + np.cross(ref - arm.O, cf[3:]))
        Fx_arm = float(F[0])
        tcp = d.site_xpos[arm.sid].copy()
        tcp_def.append(np.linalg.norm(tcp - p0))
        tcp_acc.append(np.linalg.norm(a_c * np.array([1, 0, 0]) + (d.cacc[m.body("gripper").id][3:] if False else 0)))
        Mh.append(float(np.hypot(M[0], M[1]))); Fh.append(float(np.hypot(F[0], F[1])))
        tqs.append(np.abs(tau).max()); belt.append(Fb); xs.append(x - xr)
        # world acceleration of the TCP = carriage acceleration + acceleration relative to the carriage frame
        vel = np.zeros(6); mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_SITE, arm.sid, vel, 0)
        vrel = vel[3:]; acc_rel = (vrel - prev_v) / dt if i else np.zeros(3); prev_v = vrel
        tcp_acc[-1] = float(np.linalg.norm(acc_rel + np.array([a_c, 0, 0])))
    m.opt.gravity[:] = [0, 0, -G]
    k_end = int(0.85 * n)
    post = np.array(xs[int(0.8 * n):])
    return dict(label=label, peak_tcp_acc=round(float(np.max(tcp_acc)), 2), rms_tcp_acc=round(float(np.sqrt(np.mean(np.square(tcp_acc)))), 2),
                tcp_deflection_mm_peak=round(float(np.max(tcp_def)) * 1000, 2), carriage_lag_mm_peak=round(float(np.max(np.abs(xs))) * 1000, 2),
                residual_vibration_mm=round(float(np.ptp(post)) * 500, 3), Mh_peak=round(max(Mh), 2), Fh_peak=round(max(Fh), 1),
                joint_torque_peak=round(float(max(tqs)), 2), saturated=bool(max(tqs) >= TAU - 1e-6), belt_force_peak=round(float(np.max(np.abs(belt))), 1))


def main():
    out = {}
    arm = sw.Arm(PICK, ext=EXT)
    rest = np.deg2rad([-110.0, 14.0, 87.0, -83.0])
    carry = find_carry_pose(arm)
    r_far, far = find_far(arm)
    out['far_reach_m'] = round(float(r_far), 3)
    out["poses_deg"] = dict(rest=np.rad2deg(rest).round(1).tolist(), carry=np.rad2deg(carry).round(1).tolist(), far=np.rad2deg(far).round(1).tolist())
    profs = [("hop a=0.5", *trapezoid(0.52, 0.5, 0.5)), ("hop a=1", *trapezoid(0.52, 1.0, 0.5)), ("hop a=2", *trapezoid(0.52, 2.0, 0.5)), ("e-stop 5 m/s2", *estop(0.5, 5.0))]
    rows = []
    for pose_name, q in (("rest(parked)", rest), ("carry", carry), ("far reach (farthest holdable)", far)):
        for pan_deg in (0.0, 90.0):
            for pname, T, prof in profs:
                if pose_name == "rest(parked)" and pan_deg == 90.0:
                    continue
                pan = np.deg2rad(pan_deg) if pose_name != "rest(parked)" else rest[0]
                r = run(arm, q, pan, prof, T + 1.8, f"{pose_name} pan={np.rad2deg(pan):.0f} {pname}")
                rows.append(r); print(json.dumps(r), flush=True)
    out["rows"] = rows
    Path(sys.argv[1]).write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
