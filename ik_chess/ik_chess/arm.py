"""Arm kinematics (IK on the MuJoCo model) and a servo-stepping executor for the sim.

TCP = site `gripperframe` (the point between the finger pads). Approach axis = gripper local -Z, jaw closing
axis = local -X (fixed pad at x ~ -8 mm, moving pad swings to +X). IK solves 5 joints for TCP position,
approach tilt and jaw yaw (damped least squares, several seeds, nearest-to-current solution)."""
from __future__ import annotations

import mujoco
import numpy as np
from scipy.optimize import least_squares

from .scene import ARM_JOINTS, JOINT_RANGE

LO = np.array([JOINT_RANGE[j][0] for j in ARM_JOINTS])
HI = np.array([JOINT_RANGE[j][1] for j in ARM_JOINTS])


class Kin:
    """IK/FK on a private MjData of the scene model (arm joints only)."""

    def __init__(self, model, meta):
        self.m, self.meta = model, meta
        self.d = mujoco.MjData(model)
        self.qa = meta["arm_qadr"]
        self.site = model.site("gripperframe").id
        self.gbody = model.body("gripper").id

    def fk(self, q5):
        for a, v in zip(self.qa[:5], q5):
            self.d.qpos[a] = v
        mujoco.mj_kinematics(self.m, self.d)
        R = self.d.xmat[self.gbody].reshape(3, 3)
        return self.d.site_xpos[self.site].copy(), R

    def tilt_yaw(self, q5):
        p, R = self.fk(q5)
        a = R[:, 2] * -1.0
        j = -R[:, 0]
        return p, a, j

    def solve(self, p, yaw_j, tilt_deg, q0, iters=40, tol=3e-4):
        """Fast damped-LS IK from a seed (continuation use). Residual: TCP position, approach-axis elevation
        (tilt from vertical, the azimuth is fixed by the pan joint) and jaw-axis heading.
        -> (q5, pos_err_m, tilt_err_deg, yaw_err_rad)."""
        p = np.asarray(p, float)
        t = np.deg2rad(tilt_deg)
        q = np.clip(np.asarray(q0, float), LO, HI)

        def res(qq):
            pp, a, j = self.tilt_yaw(qq)
            h = np.arctan2(j[1], j[0]) - yaw_j
            h = np.arctan2(np.sin(h), np.cos(h))
            tl = np.arccos(np.clip(-a[2], -1, 1)) - t
            return np.concatenate([(pp - p) * 1000.0, [tl * 60.0, h * 12.0]]), pp, tl, h

        r, pp, tl, h = res(q)
        lam = 1e-2
        for _ in range(iters):
            if np.linalg.norm(pp - p) < tol and abs(tl) < 0.01 and abs(h) < 0.01:
                break
            Jm = np.empty((len(r), 5))
            for i in range(5):
                dq = q.copy()
                dq[i] += 1e-5
                Jm[:, i] = (res(dq)[0] - r) / 1e-5
            step = np.linalg.solve(Jm.T @ Jm + lam * np.eye(5), -Jm.T @ r)
            qn = np.clip(q + np.clip(step, -0.3, 0.3), LO, HI)
            rn, ppn, tln, hn = res(qn)
            if rn @ rn < r @ r:
                q, r, pp, tl, h = qn, rn, ppn, tln, hn
                lam = max(lam * 0.5, 1e-6)
            else:
                lam *= 4
        return q, float(np.linalg.norm(pp - p)), float(abs(np.degrees(tl))), float(h)

    def ik(self, p, yaw, q_seed, tilt_deg=0.0, tilt_w=0.05, pos_tol=0.0008, flip_ok=True):
        """-> q5 or None. yaw: desired jaw-axis heading (rad, world, direction from fixed pad toward moving pad
        is +jaw axis); `tilt_deg` > 0 tilts the approach axis away from the base (more reach)."""
        p = np.asarray(p, float)
        # approach direction tilted `tilt` from vertical, in the vertical plane through the pan axis (outwards)
        az = np.arctan2(p[1], p[0])
        t = np.deg2rad(tilt_deg)
        a_des = np.array([np.sin(t) * np.cos(az), np.sin(t) * np.sin(az), -np.cos(t)])
        best = None
        for yy in ([yaw, yaw + np.pi] if flip_ok else [yaw]):
            def res(q):
                pp, a, j = self.tilt_yaw(q)
                dy = np.arctan2(np.sin(np.arctan2(j[1], j[0]) - yy), np.cos(np.arctan2(j[1], j[0]) - yy))
                return np.concatenate([(pp - p) * 1000.0, (a - a_des) * 1000.0 * tilt_w * 20, [dy * 20.0]])
            seeds = [np.asarray(q_seed, float)]
            pan = np.arctan2(p[1], p[0]) - np.pi / 2 * 0
            for lift, elb, wf in ((0.2, 0.4, 1.0), (-0.5, 0.3, 1.4), (0.5, 0.7, 0.5), (0.0, 1.0, 1.0)):
                q0 = np.array([np.arctan2(-p[0], p[1]) * 0 + np.arctan2(p[0], p[1]) * -1, lift, elb, wf, 0.0])
                seeds.append(q0)
            for q0 in seeds:
                q0 = np.clip(q0, LO + 1e-3, HI - 1e-3)
                sol = least_squares(res, q0, bounds=(LO, HI), xtol=1e-9, ftol=1e-9, max_nfev=60)
                pp, a, j = self.tilt_yaw(sol.x)
                err = np.linalg.norm(pp - p)
                ok_t = np.degrees(np.arccos(np.clip(a @ a_des, -1, 1))) < 3.0
                if err < pos_tol and ok_t:
                    d = np.abs(sol.x - q_seed).sum()
                    if best is None or d < best[0]:
                        best = (d, sol.x)
                    break
        return None if best is None else best[1]


class Servo:
    """Steps the physics while position-servoing arm + gripper to commanded targets. Optionally records frames."""

    def __init__(self, model, meta, data=None, hz=50.0):
        self.m, self.meta = model, meta
        self.d = data or mujoco.MjData(model)
        self.sub = int(round(1.0 / hz / model.opt.timestep))
        self.dt = self.sub * model.opt.timestep
        self.hooks = []            # callables(servo) called every control tick (renderers/recorders/monitors)
        self.q_cmd = None
        self.t = 0.0

    def q(self):
        return np.array([self.d.qpos[a] for a in self.meta["arm_qadr"]])

    def set_pose(self, q6):
        for a, v in zip(self.meta["arm_qadr"], q6):
            self.d.qpos[a] = v
        self.q_cmd = np.array(q6, float)
        for i, v in zip(self.meta["act"], q6):
            self.d.ctrl[i] = v
        mujoco.mj_forward(self.m, self.d)

    def tick(self, q6):
        self.q_cmd = np.asarray(q6, float)
        for i, v in zip(self.meta["act"], q6):
            self.d.ctrl[i] = v
        for _ in range(self.sub):
            mujoco.mj_step(self.m, self.d)
        self.t += self.dt
        for h in self.hooks:
            h(self)

    def move(self, q6, speed=1.2, min_t=0.15, settle=0.0):
        """Joint-space linear move to q6 (rad), max joint speed `speed` rad/s, smoothstep timing."""
        q6 = np.asarray(q6, float)
        q0 = self.q_cmd.copy()
        dist = np.abs(q6[:5] - q0[:5]).max()
        gdist = abs(q6[5] - q0[5])
        T = max(min_t, dist / speed, gdist / 3.0)
        n = max(1, int(np.ceil(T / self.dt)))
        for k in range(1, n + 1):
            s = k / n
            s = s * s * (3 - 2 * s)
            self.tick(q0 + (q6 - q0) * s)
        for _ in range(int(settle / self.dt)):
            self.tick(q6)

    def follow(self, qs, speed=1.0, min_seg=0.0):
        """Follow a joint-space polyline qs (list of 6-vectors) at constant max-joint speed with eased ends."""
        qs = [np.asarray(q, float) for q in qs]
        pts = [self.q_cmd.copy()] + qs
        segs = [np.abs(b[:5] - a[:5]).max() for a, b in zip(pts[:-1], pts[1:])]
        gsegs = [abs(b[5] - a[5]) / 3.0 * 1.0 for a, b in zip(pts[:-1], pts[1:])]
        dur = [max(sg / speed, gg) for sg, gg in zip(segs, gsegs)]
        T = max(sum(dur), self.dt)
        cum = np.concatenate([[0], np.cumsum(dur)])
        n = max(1, int(np.ceil(T / self.dt)))
        for k in range(1, n + 1):
            s = k / n
            s = s * s * (3 - 2 * s)
            t = min(max(s, 0), 1) * T
            i = min(np.searchsorted(cum, t, side="right") - 1, len(dur) - 1)
            a = (t - cum[i]) / dur[i] if dur[i] > 0 else 1.0
            self.tick(pts[i] + (pts[i + 1] - pts[i]) * min(a, 1.0))

    def wait(self, secs):
        for _ in range(int(secs / self.dt)):
            self.tick(self.q_cmd)
