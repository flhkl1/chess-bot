"""Closed-form IK for the SO-101 family (same inputs / outputs as `arm.Kin.solve`), issue #107.

The arm is pan (vertical axis) -> lift / elbow / wrist-flex (three parallel horizontal axes, one vertical plane, offset sideways from
the pan axis) -> wrist-roll (along the forearm direction) -> gripper whose TCP sits off the roll axis. With the target TCP position `p`,
the approach tilt and the jaw heading, the 5 joints follow without iterating on the arm:

  * the approach axis lies in the arm plane, so the tilt fixes the plane pitch Phi = lift + elbow + wrist-flex (+ constants);
  * the jaw heading is a sinusoid in the roll angle (two roots, the one with the jaws pointing the right way);
  * the lift-axis offset and the TCP offset (which depends on Phi and roll) couple pan to those, resolved by a short fixed point
    (about 5 iterations; each is a few 3-vector operations);
  * the wrist-flex joint position then needs a planar 2R solution (law of cosines; the elbow branch nearest the seed).

All geometry (link offsets, axes, the TCP site) is read from the compiled MuJoCo model, so every arm variant (short / extended /
long) works. Branch choice mimics the damped-LS solver's continuation use: the root nearest the seed `q0` for pan, elbow, roll and the
2*pi wraps. Returns None when the target is outside the arm plane's reach; `Kin.solve` then still runs as a fallback
(`install`, switched on with IK_SOLVER=closed)."""
from __future__ import annotations

import math
import os

import mujoco
import numpy as np

TWO_PI = 2.0 * math.pi


def _rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _quat_mat(q):
    m = np.zeros(9)
    mujoco.mju_quat2Mat(m, np.asarray(q, float))
    return m.reshape(3, 3)


def _wrap_near(a, ref, lo, hi):
    """a + 2*pi*k inside [lo, hi], nearest to ref; None if there is none."""
    best, bd = None, 1e9
    k0 = math.floor((lo - a) / TWO_PI)
    for k in (k0, k0 + 1, k0 + 2):
        v = a + TWO_PI * k
        if lo - 1e-9 <= v <= hi + 1e-9 and abs(v - ref) < bd:
            best, bd = v, abs(v - ref)
    return best


class _Chain:
    """Constants of one robot read from the model (see the module docstring for the frames)."""

    def __init__(self, kin):
        m, d = kin.m, kin.d
        qa = [int(a) for a in kin.qa[:5]]
        bodies, jids = [], []
        for a in qa:
            j = next(i for i in range(m.njnt) if int(m.jnt_qposadr[i]) == a)
            assert np.allclose(m.jnt_axis[j], [0, 0, 1]) and np.allclose(m.jnt_pos[j], 0), "closed-form IK expects z-axis joints at the body origin"
            jids.append(j)
            bodies.append(int(m.jnt_bodyid[j]))
        for b0, b1 in zip(bodies[:-1], bodies[1:]):
            assert int(m.body_parentid[b1]) == b0, "closed-form IK expects a serial pan-lift-elbow-flex-roll chain"
        assert bodies[4] == kin.gbody, "the gripper body must carry the wrist-roll joint"
        for a in qa:
            d.qpos[a] = 0.0
        mujoco.mj_kinematics(m, d)
        b_pan = bodies[0]
        self.xA = d.xpos[b_pan].copy()
        self.xA0 = self.xA.copy()                           # at rail 0 (Kin.set_rail shifts xA with the carriage)
        self.RA = d.xmat[b_pan].reshape(3, 3).copy()
        self.b1 = m.body_pos[bodies[1]].copy()
        self.RB1 = _quat_mat(m.body_quat[bodies[1]])
        self.n0 = self.RB1[:, 2].copy()                    # lift axis in the shoulder frame
        b2, R2 = m.body_pos[bodies[2]], _quat_mat(m.body_quat[bodies[2]])
        b3, R3 = m.body_pos[bodies[3]], _quat_mat(m.body_quat[bodies[3]])
        for R in (R2, R3):
            assert abs(R[2, 2] - 1) < 1e-9, "elbow / wrist-flex axes must be parallel to the lift axis"
        assert abs(b2[2]) < 1e-9 and abs(b3[2]) < 1e-9, "links must lie in the arm plane"
        self.c2, self.c3 = math.atan2(R2[1, 0], R2[0, 0]), math.atan2(R3[1, 0], R3[0, 0])
        self.b2, self.b3 = b2[:2].copy(), b3[:2].copy()
        self.L1, self.L2 = float(np.linalg.norm(self.b2)), float(np.linalg.norm(self.b3))
        self.be2, self.be3 = math.atan2(b2[1], b2[0]), math.atan2(b3[1], b3[0])
        self.b4 = m.body_pos[bodies[4]].copy()
        self.RB4 = _quat_mat(m.body_quat[bodies[4]])
        self.s = m.site_pos[kin.site].copy()
        self.a0 = -self.RB4[:, 2]                          # approach axis (gripper -Z) at Phi = 0, arm-plane coordinates
        assert abs(self.a0[2]) < 1e-6, "the approach axis must lie in the arm plane"
        self.al0 = math.atan2(self.a0[1], self.a0[0])
        self.lo = np.array([float(m.jnt_range[j][0]) for j in jids])
        self.hi = np.array([float(m.jnt_range[j][1]) for j in jids])
        self.pan_xy = np.asarray(kin.pan_xy, float)


def _chain(kin):
    c = getattr(kin, "_closed_chain", None)
    if c is None:
        c = kin._closed_chain = _Chain(kin)
    return c


def solve_closed_form(kin, p, yaw_j, tilt_deg, q0, lo=None, hi=None):
    """Closed-form counterpart of Kin.solve. -> (q5, pos_err_m, tilt_err_deg, yaw_err_rad), or None when no solution exists
    (target out of the arm plane's reach, a joint would leave its range, or the jaw heading cannot be met)."""
    C = _chain(kin)
    p = np.asarray(p, float)
    q0 = np.asarray(q0, float)
    t = math.radians(tilt_deg)
    lo = C.lo if lo is None else lo
    hi = C.hi if hi is None else hi
    rad = p[:2] - C.pan_xy
    rad = rad / max(float(np.hypot(rad[0], rad[1])), 1e-6)
    cy, sy = math.cos(yaw_j), math.sin(yaw_j)
    seed_phi = q0[1] + C.c2 + q0[2] + C.c3 + q0[3]
    u = C.RA.T @ (p - C.xA)                                # target in the shoulder frame at pan = 0
    Cc = C.n0[0] * u[0] + C.n0[1] * u[1]
    Ss = C.n0[0] * u[1] - C.n0[1] * u[0]
    rho = math.hypot(Cc, Ss)
    if rho < 1e-9:
        return None
    base = C.n0[2] * u[2] - float(C.n0 @ C.b1)
    psi_ref = float(q0[0])
    phi, roll = seed_phi, float(q0[4])
    psi = psi_ref
    ok = False
    RA, RB1, RB4 = C.RA, C.RB1, C.RB4
    sx, sy_, sz = C.s
    b4z = C.b4[2]
    rb4z = RB4[2]
    for it in range(30):
        cr, sr = math.cos(roll), math.sin(roll)
        off_z = b4z + rb4z[0] * (cr * sx - sr * sy_) + rb4z[1] * (sr * sx + cr * sy_) + rb4z[2] * sz     # Rz(phi) leaves z alone
        rhs = (off_z - base) / rho
        if abs(rhs) > 1.0 + 1e-12:
            return None
        da = math.acos(max(-1.0, min(1.0, rhs)))
        a_c = math.atan2(Ss, Cc)
        psi_n = None
        for c_ in (a_c + da, a_c - da):
            v = _wrap_near(c_, psi_ref, lo[0], hi[0])
            if v is not None and (psi_n is None or abs(v - psi_ref) < abs(psi_n - psi_ref)):
                psi_n = v
        if psi_n is None:
            return None
        cp, sp = math.cos(psi_n), math.sin(psi_n)
        RP = np.column_stack((cp * RA[:, 0] + sp * RA[:, 1], -sp * RA[:, 0] + cp * RA[:, 1], RA[:, 2])) @ RB1
        n_w = RP[:, 2]
        hx, hy = n_w[1], -n_w[0]
        hn = math.hypot(hx, hy)
        if hn < 1e-9:
            return None
        hx, hy = hx / hn, hy / hn
        u1x, u1y = RP[2, 0], RP[2, 1]                        # world up in the plane axes
        h1x, h1y = hx * RP[0, 0] + hy * RP[1, 0], hx * RP[0, 1] + hy * RP[1, 1]
        th_u = math.atan2(u1y, u1x)
        sgn = 1.0 if (h1x * -math.sin(th_u) + h1y * math.cos(th_u)) > 0 else -1.0
        cdel = hx * rad[0] + hy * rad[1]
        st_, ct_ = math.sin(t), math.cos(t)
        k = 1.0 / math.sqrt(st_ * st_ / max(cdel * cdel, 1e-18) + ct_ * ct_)
        gam = math.atan2(-k * ct_, (k * st_ / cdel) if abs(cdel) > 1e-9 else math.copysign(1e9, st_ if t != 0 else 1.0))
        phi_n = th_u + sgn * (math.pi / 2 - gam) - C.al0
        cf, sf = math.cos(phi_n), math.sin(phi_n)
        RPR = np.column_stack((cf * RP[:, 0] + sf * RP[:, 1], -sf * RP[:, 0] + cf * RP[:, 1], RP[:, 2]))
        m0, m1 = RPR @ RB4[:, 0], RPR @ RB4[:, 1]
        A = -(-sy * m0[0] + cy * m0[1])
        B = -(-sy * m1[0] + cy * m1[1])
        r1 = math.atan2(-A, B)
        roll_n = None
        for r in (r1, r1 + math.pi):
            if -(math.cos(r) * m0[0] + math.sin(r) * m1[0]) * cy - (math.cos(r) * m0[1] + math.sin(r) * m1[1]) * sy > 0:
                roll_n = _wrap_near(r, float(q0[4]), lo[4], hi[4])
                break
        if roll_n is None:
            return None
        conv = abs(psi_n - psi) < 1e-10 and abs(phi_n - phi) < 1e-10 and abs(roll_n - roll) < 1e-10
        psi, phi, roll = psi_n, phi_n, roll_n
        if conv:
            ok = True
            break
    kin._cf_iters = it + 1
    if not ok:
        return None
    RP = C.RA @ _rz(psi) @ C.RB1
    o1 = C.xA + C.RA @ _rz(psi) @ C.b1
    pP = RP.T @ (p - o1)
    off = _rz(phi) @ (C.b4 + C.RB4 @ (_rz(roll) @ C.s))
    W = pP - off
    if abs(W[2]) > 1e-6:
        return None
    wd2 = W[0] ** 2 + W[1] ** 2
    cphi = (wd2 - C.L1 ** 2 - C.L2 ** 2) / (2 * C.L1 * C.L2)
    if abs(cphi) > 1.0:
        return None
    dphi = math.acos(cphi)
    best = None
    for s_ in (1.0, -1.0):
        ph2 = s_ * dphi                                      # angle of link 2 relative to link 1
        a2 = _wrap_near(ph2 - C.c2 - C.be3 + C.be2, float(q0[2]), lo[2], hi[2])
        if a2 is None:
            continue
        z2 = 1.0 + (C.L2 / C.L1) * complex(math.cos(ph2), math.sin(ph2))
        a1 = _wrap_near(math.atan2(W[1], W[0]) - C.be2 - math.atan2(z2.imag, z2.real), float(q0[1]), lo[1], hi[1])
        if a1 is None:
            continue
        a3 = _wrap_near(phi - a1 - C.c2 - a2 - C.c3, float(q0[3]), lo[3], hi[3])
        if a3 is None:
            continue
        cost = abs(a2 - q0[2]) + abs(a1 - q0[1]) + abs(a3 - q0[3])
        if best is None or cost < best[0]:
            best = (cost, a1, a2, a3)
    if best is None:
        return None
    q = np.array([psi, best[1], best[2], best[3], roll])
    pp, a, j = kin.tilt_yaw(q)
    h = math.atan2(j[1], j[0]) - yaw_j
    h = math.atan2(math.sin(h), math.cos(h))
    tl = math.atan2(a[0] * rad[0] + a[1] * rad[1], -a[2]) - t
    return q, float(np.linalg.norm(pp - p)), float(abs(math.degrees(tl))), float(h)


# The callers (motion.ik_path, reach, ...) accept a solution with position error < 0.6 mm, tilt error < 2 deg and jaw heading error
# < 0.07 rad, and the damped-LS solver often lands inside that band when the exact pose is just out of reach (a joint limit). The
# closed form tries the exact pose first, then these offsets (tilt deg, heading rad), so it accepts and rejects the same targets.
RELAX = ((0.0, 0.0), (1.0, 0.0), (-1.0, 0.0), (1.9, 0.0), (-1.9, 0.0), (0.0, 0.06), (0.0, -0.06), (1.9, 0.06), (1.9, -0.06), (-1.9, 0.06), (-1.9, -0.06))


def solve_tolerant(kin, p, yaw_j, tilt_deg, q0):
    """Kin.solve contract: (q5, pos_err_m, tilt_err_deg, yaw_err_rad); a miss returns the seed with err (1 m, 90 deg, 3 rad)."""
    for dt, dy in RELAX:
        r = solve_closed_form(kin, p, yaw_j + dy, tilt_deg + dt, q0)
        if r is not None and r[1] < 1e-4:
            return r[0], r[1], abs(dt), dy
    return np.clip(np.asarray(q0, float), C_LO(kin), C_HI(kin)), 1.0, 90.0, 3.0


def C_LO(kin):
    return _chain(kin).lo


def C_HI(kin):
    return _chain(kin).hi


def install(Kin, fallback=False):
    """Make Kin.solve the closed form (the damped-LS solver stays available as Kin.solve_numeric). `fallback=True` also runs the
    numeric solver on a miss (slow: misses are the common case in the adapt loops)."""
    if getattr(Kin, "solve_numeric", None) is not None:
        return
    Kin.solve_numeric = Kin.solve

    def solve(self, p, yaw_j, tilt_deg, q0, iters=40, tol=3e-4):
        r = solve_tolerant(self, p, yaw_j, tilt_deg, q0)
        if r[1] < 1e-4 or not fallback:
            return r
        return self.solve_numeric(p, yaw_j, tilt_deg, q0, iters=iters, tol=tol)
    Kin.solve = solve


def enabled():
    return os.environ.get("IK_SOLVER", "") == "closed"
