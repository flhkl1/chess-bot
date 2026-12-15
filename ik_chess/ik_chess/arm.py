"""Arm kinematics (IK on the MuJoCo model) and a servo-stepping executor for the sim.

TCP = site `gripperframe` (the point between the finger pads). Approach axis = gripper local -Z, jaw closing
axis = local -X (fixed pad at x ~ -8 mm, moving pad swings to +X). IK solves 5 joints for TCP position,
approach tilt and jaw yaw (damped least squares, several seeds, nearest-to-current solution)."""
from __future__ import annotations

import hashlib
import os
from collections import OrderedDict

import mujoco
import numpy as np
from scipy.optimize import least_squares

from .scene import ARM_JOINTS, JOINT_RANGE

LO = np.array([JOINT_RANGE[j][0] for j in ARM_JOINTS])
HI = np.array([JOINT_RANGE[j][1] for j in ARM_JOINTS])
PRISTINE_LO, PRISTINE_HI = LO.copy(), HI.copy()        # the import-time planning range (#335): every world / Twin build starts from THESE, never from what an earlier build left in LO / HI


class _ArmFK:
    """Arm-only forward kinematics for the solver's hot loop (lossless speedup): a private model holding just the body chain from the world to the TCP site (the scene has 46 bodies, 670 geoms).
    Bitwise by construction: after compiling the chain, every constant mj_kinematics reads (body_pos/quat, jnt_pos/axis, site_pos/quat, qpos0) is COPIED from the full model, and `refresh()` re-copies them
    before each solve (a later model edit, calibration offset or sag is seen). `build` validates the result bit for bit on random configurations and returns None (full model used) on any difference."""

    @classmethod
    def build(cls, m, site, nvalid=64):
        if os.environ.get("IK_FAST_FK", "1") == "0":
            return None
        try:
            self = cls._build(m, site)
            return self if self._validate(m, nvalid) else None
        except Exception:                                   # any construction problem: keep the full model (never a wrong answer)
            return None

    @classmethod
    def _build(cls, m, site):
        self = cls()
        b, chain = int(m.site_bodyid[site]), []
        while b > 0:
            chain.append(b)
            b = int(m.body_parentid[b])
        self.bodies = chain[::-1]
        self.joints = [j for b in self.bodies for j in range(int(m.body_jntadr[b]), int(m.body_jntadr[b]) + int(m.body_jntnum[b]))]
        spec = mujoco.MjSpec()
        parent = spec.worldbody
        for i, b in enumerate(self.bodies):
            nb = parent.add_body(name=f"c{i}", pos=[float(v) for v in m.body_pos[b]], quat=[float(v) for v in m.body_quat[b]])
            nb.mass, nb.inertia, nb.explicitinertial = 1.0, [1.0, 1.0, 1.0], 1
            for j in range(int(m.body_jntadr[b]), int(m.body_jntadr[b]) + int(m.body_jntnum[b])):
                nb.add_joint(name=f"j{j}", type=mujoco.mjtJoint(int(m.jnt_type[j])), axis=[float(v) for v in m.jnt_axis[j]], pos=[float(v) for v in m.jnt_pos[j]])
            parent = nb
        parent.add_site(name="tcp", pos=[float(v) for v in m.site_pos[site]], quat=[float(v) for v in m.site_quat[site]])
        self.m = spec.compile()
        self.d = mujoco.MjData(self.m)
        assert self.m.nbody == len(self.bodies) + 1 and self.m.njnt == len(self.joints) and self.m.nsite == 1
        self.site_body = np.array(self.bodies)
        self.fq = np.array([int(m.jnt_qposadr[j]) for j in self.joints])          # qpos addresses in the full model
        self.rq = np.array([int(self.m.jnt_qposadr[i]) for i in range(len(self.joints))])      # and in the reduced one
        self.site = site
        self.refresh(m)
        return self

    def refresh(self, m):
        r, bi, ji = self.m, self.site_body, np.array(self.joints)
        r.body_pos[1:] = m.body_pos[bi]
        r.body_quat[1:] = m.body_quat[bi]
        r.jnt_pos[:] = m.jnt_pos[ji]
        r.jnt_axis[:] = m.jnt_axis[ji]
        r.site_pos[0] = m.site_pos[self.site]
        r.site_quat[0] = m.site_quat[self.site]
        r.qpos0[self.rq] = m.qpos0[self.fq]

    def _validate(self, m, n):
        rng = np.random.default_rng(0)
        d = mujoco.MjData(m)
        for _ in range(n):
            q = d.qpos.copy()
            q[self.fq] = rng.uniform(-3.0, 3.0, len(self.fq))
            d.qpos[:] = q
            mujoco.mj_kinematics(m, d)
            self.d.qpos[self.rq] = q[self.fq]
            mujoco.mj_kinematics(self.m, self.d)
            for k, b in enumerate(self.bodies):
                for x in ("xpos", "xquat", "xmat"):
                    if getattr(d, x)[b].tobytes() != getattr(self.d, x)[k + 1].tobytes():
                        return False
            if d.site_xpos[self.site].tobytes() != self.d.site_xpos[0].tobytes() or d.site_xmat[self.site].tobytes() != self.d.site_xmat[0].tobytes():
                return False
        return True


class Kin:
    """IK/FK on a private MjData of the scene model (arm joints only)."""

    def __init__(self, model, meta, k=0):
        self.m, self.meta, self.k = model, meta, k
        self.n_res = 0
        self.d = mujoco.MjData(model)
        rb = meta["robots"][k]
        self.qa = rb["qadr"]
        self.site = rb["site"]
        self.gbody = rb["gbody"]
        self.pan_xy = meta["layout"].robot_pan_axis(k)
        self.rail = rb.get("rail")
        self.pan0 = np.array(self.pan_xy, float)
        self.rail_x = 0.0
        self._fast = _ArmFK.build(model, self.site)           # arm-only FK for the solver loop, or None (full model)
        if self._fast is not None:
            f = self._fast
            try:
                self._fast_idx = (np.array([int(f.rq[int(np.where(f.fq == a)[0][0])]) for a in self.qa[:5]]), int(np.where(f.site_body == self.gbody)[0][0]) + 1, 0)
            except IndexError:                                # the solved joints or the gripper body are not on the TCP chain: keep the full model
                self._fast = None
        self._solve_cache = OrderedDict()                    # exact-key memo of solve() (see solve); per Kin, so the model identity is implicit

    def set_rail(self, x):
        """The carriage is at x metres along the rail: the pan axis (and the closed-form IK chain) follow."""
        self.rail_x = float(x)
        ax = np.asarray(self.rail["axis"], float)
        self.pan_xy = self.pan0 + self.rail_x * ax
        self.d.qpos[self.rail["qadr"]] = self.rail_x
        C = getattr(self, "_closed_chain", None)
        if C is not None:
            C.pan_xy = np.asarray(self.pan_xy, float)
            C.xA = C.xA0 + self.rail_x * np.array([ax[0], ax[1], 0.0])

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

    def tilt_yaw_deg(self, q5):
        """(signed tilt deg, jaw heading rad) of the pose, tilt signed as in solve()."""
        p, a, j = self.tilt_yaw(q5)
        rad = p[:2] - self.pan_xy
        rad = rad / max(np.linalg.norm(rad), 1e-6)
        return float(np.degrees(np.arctan2(a[0] * rad[0] + a[1] * rad[1], -a[2]))), float(np.arctan2(j[1], j[0]))

    SOLVE_CACHE_MAX = 4096          # LRU bound on the solve() memo (entries are ~100 bytes of result)

    def _solve_key(self, p, yaw_j, tilt_deg, q0, iters, tol):
        """Digest of EVERY input solve() reads, as exact float64 bytes: its arguments, the joint limits it clips to, the pan axis, the private MjData's qpos (rail carriage, base)
        with the 5 solved joints blanked, and the model arrays the kinematics reads (so a model edit, e.g. calibration joint offsets, sag, a re-laid base, misses)."""
        m = self.m
        qp = self.d.qpos.copy()
        qp[self.qa[:5]] = 0.0
        h = hashlib.blake2b(digest_size=32)
        for a in (np.asarray(p, float), np.array([yaw_j, tilt_deg, tol], float), np.asarray(q0, float), LO, HI, np.asarray(self.pan_xy, float), qp,
                  m.body_pos, m.body_quat, m.jnt_pos, m.jnt_axis, m.site_pos, m.site_quat):
            h.update(np.ascontiguousarray(a, dtype=np.float64).tobytes())
        h.update(repr((int(iters), self.gbody, self.site)).encode())
        return h.digest()

    def solve(self, p, yaw_j, tilt_deg, q0, iters=40, tol=3e-4):
        """Exact-key memo around _solve, (IK_SOLVE_CACHE=0 turns it off; lossless, gated on GitHub: a hit returns fresh copies of the stored result, adds the stored n_res so the planner's search budgets
        count the same work, and leaves the private MjData where the cold call left it: qpos of the 5 joints at the last evaluated pose, kinematics run)."""
        if os.environ.get("IK_SOLVE_CACHE", "1") == "0":
            return self._solve(p, yaw_j, tilt_deg, q0, iters, tol)
        key = self._solve_key(p, yaw_j, tilt_deg, q0, iters, tol)
        hit = self._solve_cache.get(key)
        if hit is not None:
            self._solve_cache.move_to_end(key)
            q, pe, te, he, dres, last_qq = hit
            self.n_res += dres
            for a, v in zip(self.qa[:5], last_qq):
                self.d.qpos[a] = v
            mujoco.mj_kinematics(self.m, self.d)
            return q.copy(), pe, te, he
        n0 = self.n_res
        q, pe, te, he = self._solve(p, yaw_j, tilt_deg, q0, iters, tol)
        self._solve_cache[key] = (q.copy(), pe, te, he, self.n_res - n0, np.array(self._last_qq, float))
        if len(self._solve_cache) > self.SOLVE_CACHE_MAX:
            self._solve_cache.popitem(last=False)
        return q, pe, te, he

    def _solve(self, p, yaw_j, tilt_deg, q0, iters=40, tol=3e-4):
        """_solve_core, then leave the full MjData exactly where the all-full-model solve left it (5 joints at the last evaluated pose, kinematics run), also on an exception."""
        self._last_qq = None
        try:
            return self._solve_core(p, yaw_j, tilt_deg, q0, iters, tol)
        finally:
            if self._fast is not None and self._last_qq is not None:
                for a, v in zip(self.qa[:5], self._last_qq):
                    self.d.qpos[a] = v
                mujoco.mj_kinematics(self.m, self.d)

    def _solve_core(self, p, yaw_j, tilt_deg, q0, iters=40, tol=3e-4):
        """Fast damped-LS IK from a seed (continuation use). Residual: TCP position, approach-axis elevation
        (tilt from vertical, the azimuth is fixed by the pan joint) and jaw-axis heading.
        -> (q5, pos_err_m, tilt_err_deg, yaw_err_rad)."""
        p = np.asarray(p, float)
        t = np.deg2rad(tilt_deg)
        q = np.clip(np.asarray(q0, float), LO, HI)
        rad = p[:2] - self.pan_xy                       # tilt is signed: + leans the approach axis away from the pan axis
        rad = rad / max(np.linalg.norm(rad), 1e-6)

        f = self._fast
        if f is not None:                       # the reduced chain model: refresh its constants from the full model, take the carriage qpos from the full MjData
            f.refresh(self.m)
            f.d.qpos[f.rq] = self.d.qpos[f.fq]
            fqa, fgb, fsite = self._fast_idx

        def ty(qq):
            if f is None:
                return self.tilt_yaw(qq)
            f.d.qpos[fqa] = qq
            mujoco.mj_kinematics(f.m, f.d)
            R = f.d.xmat[fgb].reshape(3, 3)
            return f.d.site_xpos[fsite].copy(), R[:, 2] * -1.0, -R[:, 0]

        def res(qq):
            self._last_qq = qq
            self.n_res += 1                      # #307: the unit of IK cost; the planner's search budgets count it (never the wall clock)
            pp, a, j = ty(qq)
            h = np.arctan2(j[1], j[0]) - yaw_j
            h = np.arctan2(np.sin(h), np.cos(h))
            tl = np.arctan2(a[0] * rad[0] + a[1] * rad[1], -a[2]) - t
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


# Resting (parking) pose, USER RULE 2026-11-23: every arm rests like the regular SO-101 -- facing forward (pan 0), folded on its stops -- never sideways. It may hide the camera's view of the board.
# Stock rig: calib/ik_real.json home_q_deg is [-2.9, -99.83, 89.64, -99.94, 11.8]; here pan 0, roll 0, wrist at the model's +-95 deg range. Long arms (shoulder spring post: lift >= -57 deg, scene.LIFT_LIMIT_LONG)
# cannot fold the lift that far: LONG_REST_Q keeps pan 0 and folds as far as the post allows (chosen by scripts/find_center_home.py, ik_chess/docs/REST_POSE.md).
STOCK_REST_Q = np.array([0.0, -1.7424, 1.5645, -1.6500, 0.0, 0.3])
LONG_REST_Q = np.array([0.0, -0.9077, 1.4500, -1.5707, -1.2, 0.3])   # pan 0, lift 52 deg back (spring post -57), elbow 83, wrist -90 (5 deg off every stop), roll -1.2 (keeps the camera housing off the base): evaluated at 57 mm / 25 mm, no hard failure, clear chain to ready (50 mm), power-off fall touches nothing (29 mm)
HOME_Q = STOCK_REST_Q.copy()          # the planner's parking pose: set per arm by scene.apply_joint_limits (unless HOME_FIXED: a rig's own calib home_q_deg), mutated IN PLACE
HOME_FIXED = False
PRISTINE_HOME_Q = HOME_Q.copy()                         # a Twin whose config names no home_q_deg gets THIS (and HOME_FIXED False), not the previous Twin's parking pose (#335)


def rest_q(long_arm: bool) -> np.ndarray:
    """The default resting pose of an arm: stock fold, or the long arm's fold against its spring post."""
    return (LONG_REST_Q if long_arm else STOCK_REST_Q).copy()


class Clock:
    def __init__(self):
        self.t = 0.0
        self.hooks = []


STALL = 2.94                 # N.m, STS3215 at 12 V (30 kg.cm)
TORQUE_FRAC = float(__import__("os").environ.get("IK_TORQUE_FRAC", "0.8"))      # planned |torque| (gravity + inertia + damping) <= this fraction of stall on every joint.
# REAL SERVO NOTE (#141, nov21 rig): the STS3215's protection is Overload_Torque 80 % then Protective_Torque 20 %: a SUSTAINED load above 80 % of the stall torque drops the servo to 20 %
# (the real elbow stalled leaving the parking pose). A plan that sits at 0.8 of stall is AT the trip threshold, not safely below it: for the real arm set IK_TORQUE_FRAC to 0.6 or less, so the
# sustained load keeps a margin to the 80 % trip. (The sim default stays 0.8: it is the sim's own limit and changes the retimed durations of every game.)


class TorqueModel:
    """Inverse dynamics of the arm along a joint path (MuJoCo mj_inverse on a private copy of the model: armature, link inertia and
    joint damping included; contacts disabled; every non-arm body parked far away). ratio(t, q) -> (N,) worst joint |tau| / limit.
    The long arm's shoulder spring (passive tendon) IS in this model (mj_inverse includes the tendon stiffness): checked with scripts/spring_in_tm.py, the shoulder
    torque differs by up to 0.96 N.m with the stiffness zeroed (the spring is slack at shoulder lifts below about -0.3 rad, so the grid there shows no difference)."""

    def __init__(self, model, meta, k=0, frac=TORQUE_FRAC, stall=STALL):
        import os
        import tempfile
        with tempfile.TemporaryDirectory() as td:          # /tmp is RAM: the compiled copy is removed as soon as it is loaded
            f = os.path.join(td, "m.mjb")
            mujoco.mj_saveModel(model, f)
            self.m = mujoco.MjModel.from_binary_path(f)
        self.m.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_CONTACT) | int(mujoco.mjtDisableBit.mjDSBL_LIMIT)   # a path grazing a joint limit would add huge constraint forces
        self.d = mujoco.MjData(self.m)
        self.rb = meta["robots"][k]
        self.qa = self.rb["qadr"][:5]
        self.va = self.rb["vadr"][:5]
        self.limit = frac * stall
        for j in range(self.m.njnt):                       # park every free body far away (no interaction anyway)
            if self.m.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE:
                a = self.m.jnt_qposadr[j]
                self.d.qpos[a:a + 7] = [10 + 0.1 * j, 10, 5, 1, 0, 0, 0]

    def tau(self, q5, v5, a5):
        d = self.d
        for i, qa in enumerate(self.qa):
            d.qpos[qa] = q5[i]
        d.qvel[:] = 0
        d.qacc[:] = 0
        for i, va in enumerate(self.va):
            d.qvel[va] = v5[i]
            d.qacc[va] = a5[i]
        mujoco.mj_inverse(self.m, d)
        return np.array([d.qfrc_inverse[va] for va in self.va])

    def profile(self, t, q):
        """(N,5) torque along the sampled path (finite-difference velocity / acceleration)."""
        q5 = np.asarray(q)[:, :5]
        dt = np.diff(t)
        dt = np.concatenate([dt, dt[-1:]])[:, None] if len(dt) else np.ones((len(q5), 1)) * 0.02
        v = np.gradient(q5, t, axis=0) if len(t) > 2 else np.zeros_like(q5)
        a = np.gradient(v, t, axis=0) if len(t) > 2 else np.zeros_like(q5)
        return np.array([self.tau(q5[i], v[i], a[i]) for i in range(len(q5))])

    def ratio(self, t, q):
        """Worst joint of (dynamic torque) / (budget left after gravity): budget = 80 % of stall - |gravity torque| (at least 0.25 N.m).
        Time-stretching can only reduce the dynamic part, so poses whose gravity torque alone exceeds the budget are reported by
        `static_over` instead of stretching the move forever."""
        tot = self.profile(t, q)
        q5 = np.asarray(q)[:, :5]
        grav = np.array([self.tau(q5[i], np.zeros(5), np.zeros(5)) for i in range(len(q5))])
        dyn = tot - grav
        room = np.maximum(self.limit - np.abs(grav), 0.25)
        self.static_over = float((np.abs(grav).max(1) > self.limit).mean())
        return (np.abs(dyn) / room).max(1)


import os as _os0
SPLINE_MAX_DEV = float(_os0.environ.get("IK_SPLINE_MAX_DEV", "0.06"))      # rad: largest joint deviation of the smoothed trajectory from the waypoint polyline before falling back to PCHIP


def first_lag_violation(err, limit=0.08, ticks=5):
    """Index of the sample that completes `ticks` consecutive samples with err > limit (None if there is none): the tracking-monitor rule, usable on a recorded trace."""
    n = 0
    for i, e in enumerate(np.asarray(err, float)):
        n = n + 1 if e > limit else 0
        if n >= ticks:
            return i
    return None


class TrackingError(Exception):
    """An arm joint lags its commanded trajectory by more than the limit: the executor froze the arm where it is."""


class SimOverflow(Exception):
    """MuJoCo aborted a step with a FatalError (arena / stack overflow with too many simultaneous contacts, #432). The run cannot continue; the harness reports a failed move (phase "sim_overflow"), never a crash."""


def checked_step(m, d):
    """mujoco.mj_step that turns MuJoCo's FatalError (a stack / arena overflow) into SimOverflow with the contact count that caused it."""
    try:
        mujoco.mj_step(m, d)
    except mujoco.FatalError as e:
        raise SimOverflow(f"MuJoCo aborted the step ({str(e).splitlines()[0]}; ncon {d.ncon}, nefc {d.nefc}): raise the arena (scene.ARENA_BYTES / IK_MJ_MEMORY) or reduce the contacts") from e


class TorqueInfeasible(Exception):
    """No retiming within the allowed stretch keeps the trajectory inside the torque limit (gravity + spring + acceleration): refuse to execute it."""


def band_violation(X, slo, shi, tol=0.01, ovs=0.02):
    """How far (rad) the samples X (N, 5) go outside the STRICT joint range [slo, shi] where that is not allowed. The widened band beyond the range (the parking pose rests ON the hard stop; pushing into a stop under
    P-control saturates the load) may be used only at the start (leaving it until the first re-entry, never deeper than the start + `ovs` rad of smoothing overshoot) and at the end (the last stretch, never deeper than the end pose + `ovs`): the team's start-outside rule."""
    X = np.asarray(X, float)
    worst = 0.0
    for j in range(X.shape[1]):
        x = X[:, j]
        d = np.maximum(slo[j] - x, x - shi[j])
        out = d > tol
        if not out.any():
            continue
        if out[0]:
            k = int(np.argmin(out)) if not out.all() else len(x)
            if d[:k].max() <= d[0] + ovs:
                out[:k] = False
        if out.any() and out[-1]:
            m = len(x) - 1 - (int(np.argmin(out[::-1])) if not out.all() else len(x))
            if d[m + 1:].max() <= d[-1] + ovs:
                out[m + 1:] = False
        if out.any():
            worst = max(worst, float(d[out].max()))
    return worst


class Servo:
    """Steps the physics while position-servoing arm + gripper to commanded targets. Optionally records frames."""

    def __init__(self, model, meta, k=0, data=None, clock=None, hz=50.0):
        self.m, self.meta, self.k = model, meta, k
        self.rb = meta["robots"][k]
        self.d = data or mujoco.MjData(model)
        self.sub = int(round(1.0 / hz / model.opt.timestep))
        self.dt = self.sub * model.opt.timestep
        self.clock = clock or Clock()     # shared by all robots of a world: time and per-tick hooks (recorders, monitors)
        self.q_cmd = None
        _env = __import__("os").environ
        if type(self).SERVO_FF is None:
            self.SERVO_FF = _env.get("IK_SERVO", "") == "ff"
        if type(self).SERVO_KP is None:
            self.SERVO_KP = float(_env.get("IK_SERVO_KP", "20.0"))
        if type(self).SERVO_KV is None:
            self.SERVO_KV = float(_env.get("IK_SERVO_KV", "1.5"))
        from . import calib_error, realservo
        self.calib_off = calib_error.joint_offsets()       # #478: IK_CALIB_ERR=<seed> injects a joint calibration residual the planner cannot see (zeros = off)
        from .scene import arm_name as _arm_name
        _an = _arm_name(self.meta.get("arm", "short"))
        self._rs = realservo.RealServo(_an) if (realservo.enabled(_an) and not self.SERVO_FF) else None     # #478: the real servo's standing + dynamic lag between the plan and the actuator (IK_REAL_SERVO=0 restores the ideal servo)
        _tl = __import__("os").environ.get("IK_TRACKLOG")           # data for the tracking thresholds: per-tick (joint lag, TCP deviation, planned clearance), saved at exit
        self.track_log = [] if _tl else None
        if _tl:
            import atexit
            atexit.register(lambda: np.save(_tl, np.array(self.track_log, float)))
        self.last_run = dict(T=0.0, L=0.0, tcp_len=0.0, tightened=0)      # set by every run/run_mj, also for trivial paths (flush() logs it)
        self.run_log = []                  # per executed trajectory: kind, duration, jerk (both laws)
        self.law_log = []                  # per executed trajectory: the time-law report (binding limits, times)
        self.held_info = None              # timelaw.HeldPiece of the piece in the jaws (set by Motion before a flush), else None

    @property
    def hooks(self):
        return self.clock.hooks

    @property
    def t(self):
        return self.clock.t

    def q(self):
        return np.array([self.d.qpos[a] for a in self.rb["qadr"]]) - self.calib_off

    def set_pose(self, q6):
        for a, v, o in zip(self.rb["qadr"], q6, self.calib_off):
            self.d.qpos[a] = v + o
        self.q_cmd = np.array(q6, float)
        if self._rs is not None:
            self._rs.reset(q6)
        for i, v in zip(self.rb["act"], q6):
            self.d.ctrl[i] = v + self.calib_off[list(self.rb["act"]).index(i)]
        mujoco.mj_forward(self.m, self.d)

    import os as _os
    # #414: None = follow the environment AT CONSTRUCTION, the moment scene.py reads the same variables for the actuator gains (it used to be read once at import: a pytest process that imported the planner
    # first and set IK_SERVO=ff later got soft gains WITHOUT the feed-forward). A bool / float set on the class (a test's monkeypatch.setattr) still wins.
    SERVO_FF = None          # #111: soft position loop + inverse-dynamics torque feed-forward (scene.py sets the actuator gains)
    SERVO_KP = None          # N.m/rad: stall torque at 0.15 rad error (IK_SERVO_KP, default 20)
    SERVO_KV = None          # N.m.s/rad (IK_SERVO_KV, default 1.5)
    KV_OVER_KP = 2.731 / 998.22        # actuator damping / stiffness of the STS3215 model (s)

    TRACK_LIMIT = float(_os.environ.get("IK_TRACK_LIMIT", "0.25"))         # rad: max joint lag behind the command before the executor freezes (14 deg; normal fast moves lag up to ~0.1, the runaway command lagged by metres of angle)
    TRACK_TICKS = 5                                                       # consecutive 20 ms control ticks over the limit
    MAX_STRETCH = float(_os.environ.get("IK_MAX_STRETCH", "16.0"))         # retiming may stretch a move at most this many times its nominal duration

    def _joint_limits(self):
        if getattr(self, "_jl", None) is None:
            lo, hi = [], []
            for a in self.rb["qadr"][:5]:
                j = int(np.flatnonzero(self.m.jnt_qposadr == a)[0])
                lo.append(self.m.jnt_range[j][0]); hi.append(self.m.jnt_range[j][1])
            self._jl = (np.array(lo), np.array(hi))
        return self._jl

    stats = {"runs": 0, "pchip": 0}          # run_mj calls / calls executed on the PCHIP fallback instead of the smoothing spline (IK_SPLINE_STATS prints them at exit)
    TCP_DEV_MAX = float(_os.environ.get("IK_TCP_DEV_MAX", "0.060"))        # m: free-space cap on the TCP deviation from the planned TCP (clean 15-ply game: p99 22 mm, max 47.5 mm in free space)
    TCP_CLEAR_MARGIN = 0.002                                               # m: near a piece the cap is (planned clearance - this)
    TCP_DEV_FLOOR = float(_os.environ.get("IK_TCP_DEV_FLOOR", "0.003"))    # m: never tighter than this (grasping/pressing are in contact by design)

    def _monitor(self, q6, clear=None):
        """Tracking monitor (every executed trajectory). Cartesian and clearance-aware: freeze when the TCP deviates from the PLANNED TCP by more than
        max(TCP_DEV_FLOOR, min(TCP_DEV_MAX, planned clearance at that instant - TCP_CLEAR_MARGIN)) for TRACK_TICKS ticks; a loose per-joint cap
        (TRACK_LIMIT) is only a backstop. Freeze every joint where it is and fail loudly; never keep commanding the others."""
        qm = self.q()[:5]
        qp = np.asarray(q6)[:5]
        if self._rs is not None:
            qp = qp - self._rs.lag          # lag-referenced guard (#414, #454 row 9): the model's own predictable lag is not a fault
        err = float(np.abs(qm - qp).max())          # measured angle vs the PLANNED trajectory row (not the feed-forward-augmented ctrl: a runaway ctrl must not define its own reference)
        dev = float(np.linalg.norm(self._fk_tcp(qm) - self._fk_tcp(qp)))
        cap = self.TCP_DEV_MAX if clear is None else max(self.TCP_DEV_FLOOR, min(self.TCP_DEV_MAX, float(clear) - self.TCP_CLEAR_MARGIN))
        lg = getattr(self, "track_log", None)
        if lg is not None:
            lg.append((err, dev, np.inf if clear is None else float(clear)))
        bad = err > self.TRACK_LIMIT or dev > cap
        self._lag_n = (getattr(self, "_lag_n", 0) + 1) if bad else 0
        if self._lag_n >= self.TRACK_TICKS:
            qn = self.q().copy()
            self.q_cmd = qn
            for i, v in zip(self.rb["act"], qn):
                self.d.ctrl[i] = v + self.calib_off[list(self.rb["act"]).index(i)]
            self._lag_n = 0
            raise TrackingError(f"the tool tip is {dev * 1000:.1f} mm off the planned path (limit {cap * 1000:.1f} mm; joint lag {err:.3f} rad, backstop {self.TRACK_LIMIT}) for {self.TRACK_TICKS} ticks: arm frozen at the current pose")

    def tick(self, q6):
        """One control tick (50 Hz). Velocity feedforward: the position actuator is force = kp (ctrl - q) - kv qdot, so
        ctrl = q_cmd + (kv/kp) qdot_cmd removes the lag the servo's own damping would add (a real servo regulates its
        speed the same way); the torque limit still applies."""
        q6 = np.asarray(q6, float)
        prev = self.q_cmd if self.q_cmd is not None else q6
        if self.SERVO_FF:
            # realistic STS3215-like position loop (soft kp, damped) + the trajectory's inverse-dynamics torque fed forward (gravity, inertia, spring,
            # damping from mj_inverse): the actuator force is kp (q_ref - q) + kv (qd_ref - qd) + tau_ff, so the feedback only corrects the error
            qd = (q6 - prev) / self.dt
            qdd = (qd - getattr(self, "_qd_prev", np.zeros(6))) / self.dt
            self._qd_prev = qd
            tm = self._torque_model()
            tau = tm.tau(q6[:5], qd[:5], qdd[:5]) if tm is not None else np.zeros(5)
            self.last_tau_ff = tau
            ff = np.zeros(6)
            ff[:5] = (tau + self.SERVO_KV * qd[:5]) / self.SERVO_KP
        else:
            ff = (q6 - prev) / self.dt * self.KV_OVER_KP
            ff[5] = 0.0
        self.q_cmd = q6
        if self._rs is not None:
            tm_ = self._torque_model()
            tau_h = tm_.tau(q6[:5], np.zeros(5), np.zeros(5)) if tm_ is not None else np.zeros(5)
            q6 = q6.copy()
            q6[:5] = self._rs.target(q6[:5], tau_h, self.dt)      # the actuator is sent where the REAL servo would be (plan minus its lag); self.q_cmd keeps the plan
        bias = None if getattr(self, "ctrl_bias_fn", None) is None else np.asarray(self.ctrl_bias_fn(q6), float)       # validation only: a systematic servo offset (the real arm's residual sag)
        for k_, (i, v, f) in enumerate(zip(self.rb["act"], q6, ff)):
            self.d.ctrl[i] = v + f + self.calib_off[k_] + (0.0 if bias is None or k_ >= len(bias) else bias[k_])
        for _ in range(self.sub):
            checked_step(self.m, self.d)
        self.clock.t += self.dt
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

    def run(self, Q6, cap=None, v_scale=1.0):
        """Execute a joint path (list of 6-vectors, starting AFTER the current command) as ONE time-parameterised
        trajectory (see traj.retime): smooth, speed/acceleration limited, slow where cap < 1."""
        from .traj import retime
        pts = np.vstack([self.q_cmd[None], np.asarray(Q6, float)])
        cp = None if cap is None else np.concatenate([[cap[0]], np.asarray(cap, float)])
        import os
        if os.environ.get('IK_DUMP'):
            np.save(os.environ['IK_DUMP'] + f'_{len(os.listdir(os.path.dirname(os.environ["IK_DUMP"])))}.npy', np.column_stack([pts, np.ones(len(pts)) if cp is None else cp]))
        tm = self._torque_model()
        t, q = retime(pts, cp, dt=self.dt, v_scale=v_scale, torque_fn=(None if tm is None else tm.ratio))
        self.last_torque_ratio = None if tm is None else float(tm.ratio(t, q).max())
        self.last_run = dict(T=float(t[-1]), L=float((np.abs(np.diff(pts, axis=0)) / np.array([3.0, 2.2, 2.6, 3.4, 3.4, 3.0])).max(1).sum()))
        for row in q[1:]:
            self.tick(row)
            self._monitor(row)

    TOPP_MAX_X_NOM = float(os.environ.get("IK_TOPP_MAX_X_NOM", "4.0"))     # the TOPP time may not exceed this many times the reference-style nominal time of the same path
    TIME_LAW = os.environ.get("IK_TIME_LAW", "minjerk")          # "minjerk" (default) | "topp" (#111, timelaw.py)
    TORQUE_LIMITED = True
    MINJERK = True            # reference-style timing: min-jerk over the whole path, T = 0.30 + 1.05 sqrt(L) (scaled up only if a limit needs it)

    def predict_measured(self, q):
        """#568: the pose stream the REAL servo model would reach for the commanded stream `q` (rows of 6, as run_mj returns with dry=True): plan minus its lag (droop + velocity lag + play), tick by tick from the
        servo's present state, on a COPY (nothing changes). None when the servo is ideal (IK_REAL_SERVO=0): the executed path is the commanded one."""
        if self._rs is None:
            return None
        import copy
        rs = copy.deepcopy(self._rs)
        tm = self._torque_model()
        out = np.array(q, float)
        z5 = np.zeros(5)
        for i, row in enumerate(out):
            tau = tm.tau(row[:5], z5, z5) if tm is not None else z5
            out[i, :5] = rs.target(row[:5], tau, self.dt)
        return out

    def run_mj(self, Q6, tcp_len=None, t_scale=1.0, dry=False):
        """Execute a joint path (list of 6-vectors AFTER the current command) as one rest-to-rest minimum-jerk trajectory:
        position along the path s(t) = 10 t^3 - 15 t^4 + 6 t^5 (t normalised), duration T = 0.30 + 1.05 sqrt(L) with L the TCP path
        length (m) (or 0.35 m/rad x the largest joint travel for joint-space moves). T is stretched only if the joint speed limit
        or 80 % of the stall torque (inverse dynamics, see TorqueModel) would be exceeded."""
        from .traj import VMAX, _spline
        pts = np.vstack([self.q_cmd[None], np.asarray(Q6, float)])
        keep = [0] + [i for i in range(1, len(pts)) if np.abs(pts[i] - pts[i - 1]).max() > 1e-7]
        pts = pts[keep]
        if len(pts) < 2:
            self.last_run = dict(T=0.0, L=0.0, tcp_len=0.0, tightened=0)
            return
        dq = np.abs(np.diff(pts, axis=0))
        S = np.concatenate([[0], np.cumsum(dq[:, :5].max(1) + 0.3 * dq[:, 5])])
        if tcp_len is None:
            from .arm import Kin  # noqa: F401
            tcp = np.array([self._fk_tcp(q) for q in pts[:: max(1, len(pts) // 60)]])
            tcp_len = float(np.linalg.norm(np.diff(tcp, axis=0), axis=1).sum()) if len(tcp) > 1 else 0.0
        L = max(tcp_len, 0.35 * float(dq[:, :5].sum(0).max() if False else np.abs(pts[-1, :5] - pts[0, :5]).max()))
        sp = _spline(S, pts)
        self.last_tighten = 0
        chk = getattr(self, "exec_check", None)
        if chk is not None and len(pts) > 3:
            # collision-check the EXECUTED (smoothed) path densely; where it is closer to something than the waypoint path was, pin the waypoints there
            ss = np.linspace(0, S[-1], int(max(60, min(400, (S[-1] / 0.01)))))
            lin = np.stack([np.interp(ss, S, pts[:, j]) for j in range(pts.shape[1])], -1)
            cl_plan = np.asarray(chk(lin))
            tight = np.zeros(len(pts), bool)
            self._last_tight = tight
            for it in range(3):
                cl_exec = np.asarray(chk(sp(ss)))
                bad = (cl_exec < cl_plan - 0.0007) & (cl_exec < 0.005)
                if not bad.any():
                    break
                for s_bad in ss[bad]:
                    tight |= np.abs(S - s_bad) <= 3 * max(np.median(np.diff(S)), 1e-6)
                sp = _spline(S, pts, tight=tight)
                self.last_tighten += 1
        # spline fidelity guard: the smoothing spline may leave the waypoint polyline by IK jitter only. On an ill-conditioned path (very uneven spacing, dense
        # runs next to long jumps) it overshoots wildly (g004 ply 3: the commanded pan swung to +7.4 rad and back while the planned path was a safe arc).
        # Detect that against the piecewise-linear path and fall back to the shape-preserving PCHIP interpolant (no overshoot).
        sdn = np.linspace(0, S[-1], max(120, int(S[-1] / 0.01)))
        lin = np.stack([np.interp(sdn, S, pts[:, j]) for j in range(pts.shape[1])], -1)
        dev = float(np.abs(sp(sdn)[:, :5] - lin[:, :5]).max())
        self.last_spline_dev = dev
        _dump = __import__("os").environ.get("IK_DUMP_WP")
        if _dump and dev > 0.5:                       # diagnostics: save the exact waypoints of an ill-conditioned smoothing (becomes a test fixture)
            np.savez(_dump.replace(".npy", f"_{int(dev * 100)}.npz"), pts=pts, tight=getattr(self, "_last_tight", np.zeros(len(pts), bool)))
        if dev > SPLINE_MAX_DEV:
            from scipy.interpolate import PchipInterpolator
            sp = PchipInterpolator(S, pts, axis=0)
            self.last_spline_fallback = True
        else:
            self.last_spline_fallback = False
        # the commanded stream must stay inside every joint's range (the sim / the real servo would clamp it silently and the arm would follow a path nobody planned)
        qd_ = sp(sdn)
        lo, hi = self._joint_limits()
        wp_over = np.maximum(lo - pts[:, :5], pts[:, :5] - hi)          # the WAYPOINTS themselves outside the range: the plan is infeasible on the real arm, never exempt
        over = np.maximum(lo - qd_[:, :5], qd_[:, :5] - hi).max(0)
        if (over > 0.01).any() and not self.last_spline_fallback:
            # the smoother's overshoot left the joint range although the waypoints are inside it: the shape-preserving interpolant cannot overshoot them
            from scipy.interpolate import PchipInterpolator
            sp = PchipInterpolator(S, pts, axis=0)
            self.last_spline_fallback = True
            qd_ = sp(sdn)
            over = np.maximum(lo - qd_[:, :5], qd_[:, :5] - hi).max(0)
        sr = getattr(self, "strict_range", None)
        if sr is not None and __import__("os").environ.get("IK_JOINT_CHECK", "1") == "1":
            bv = max(band_violation(qd_[:, :5], *sr), band_violation(pts[:, :5], *sr))
            if bv > 0:
                raise TorqueInfeasible(f"[{getattr(self, 'run_kind', '?')}] the plan goes {bv:.2f} rad into the widened parking band mid-move (the band beyond the joint range is for the parking start and end only: refused)")
        if (over > 0.01).any() and __import__("os").environ.get("IK_JOINT_CHECK", "1") == "1":
            wi, wj = np.unravel_index(int(np.argmax(wp_over)), wp_over.shape)
            if __import__("os").environ.get("IK_DUMP_REFUSED"):
                np.save(__import__("os").environ["IK_DUMP_REFUSED"], pts)
            raise TorqueInfeasible(f"[{getattr(self, 'run_kind', '?')}] commanded trajectory leaves the joint range by up to {float(over.max()):.2f} rad (joint {int(np.argmax(over))}); waypoint {wi} of {len(pts)} is {float(wp_over.max()):.2f} rad outside on joint {wj} (value {float(pts[wi, wj]):.2f}, range {float(lo[wj]):.2f}..{float(hi[wj]):.2f}): refused")
        chk = getattr(self, "exec_check", None)
        if chk is not None and len(pts) > 3:           # final dense clearance check of EXACTLY the stream that will be commanded (after any fallback)
            cl_p = np.asarray(chk(lin))

            def _bad(spl):
                cl_e = np.asarray(chk(spl(sdn)))
                bf = ((cl_e < cl_p - 0.0007) & (cl_e < 0.005)) | ((cl_e < -0.0006) & (cl_p >= -0.0006))      # worse than the plan, or newly in contact where the plan was not (a plan that starts in contact, e.g. leaving the pressed button, is its own business)
                return cl_e, bf
            if float(cl_p[0]) < -0.0006:
                raise TorqueInfeasible(f"the path starts {float(cl_p[0]) * 1000:.1f} mm inside a piece/tray (planned clearance below -0.6 mm at the first sample): refused")
            cl_e, badf = _bad(sp)
            if badf.any():
                # the smoother cut a corner of a tight path (castling: king and rook side by side): the shape-preserving interpolant follows the waypoints, i.e. the planned clearance
                from scipy.interpolate import PchipInterpolator
                cand = [] if self.last_spline_fallback else [PchipInterpolator(S, pts, axis=0)]
                # PCHIP alone still cuts the corner where a LONG straight segment (a slide-in at constant height) meets the short ones of a lift column: its end tangent
                # leans into the lift and the long segment dips 8 mm (castling rook carry next to the king: the jaw dipped into the board). Subdivide every segment to
                # at most 0.05 of the path parameter first: the interpolant then follows the polyline everywhere and only rounds the corners.
                Ssub = np.unique(np.concatenate([S, np.linspace(0, S[-1], int(np.ceil(S[-1] / 0.05 - 1e-9)) + 1)]))
                cand.append(PchipInterpolator(Ssub, np.stack([np.interp(Ssub, S, pts[:, j]) for j in range(pts.shape[1])], -1), axis=0))
                for sp_c in cand:
                    cl_c, bad_c = _bad(sp_c)
                    if not bad_c.any():
                        sp, cl_e, badf = sp_c, cl_c, bad_c
                        self.last_spline_fallback = True
                        break
            if badf.any():
                raise TorqueInfeasible(f"executed (smoothed) path is {float(cl_e.min()) * 1000:.1f} mm from a piece/tray where the waypoint path had {float(cl_p[badf].min()) * 1000:.1f} mm: refused"
                                       f" (worst at {float(np.argmax(badf * (cl_p - cl_e))) / len(cl_e):.2f} of the path, {int(badf.sum())} of {len(cl_e)} samples, plan {float(cl_p[np.argmax(badf * (cl_p - cl_e))]) * 1000:.1f} vs executed {float(cl_e[np.argmax(badf * (cl_p - cl_e))]) * 1000:.1f} mm)")
        tm = self._torque_model()
        T_nom = (0.30 + 1.05 * np.sqrt(max(L, 1e-4))) * t_scale

        def retime(spl):
            """min-jerk time law on `spl`, stretched until the speed and 80 % torque limits hold; raises TorqueInfeasible past MAX_STRETCH x the nominal time."""
            T = T_nom
            for it in range(8):
                n = int(np.ceil(T / self.dt)) + 1
                tau = np.linspace(0, 1, n)
                f = tau ** 3 * (10 - 15 * tau + 6 * tau ** 2)
                q = spl(f * S[-1])
                t = tau * T
                v = np.gradient(q, t, axis=0)
                rv = float((np.abs(v[:, :5]) / VMAX[:5]).max())
                rt = float(tm.ratio(t, q).max()) if tm is not None else 0.0
                self.last_torque_ratio = rt
                if it == 0 and tm is not None:
                    prof = tm.profile(t, q)
                    self.first_diag = dict(rv_joint=(np.abs(v[:, :5]) / VMAX[:5]).max(0).round(2).tolist(), tau_peak=np.abs(prof).max(0).round(2).tolist(), T0=float(T))
                k = max(1.0, rv, np.sqrt(rt) if rt > 1.0 else 1.0)
                if k <= 1.0:
                    return T, q
                T *= min(k * 1.04, 1.6)
                if T > self.MAX_STRETCH * T_nom:
                    raise TorqueInfeasible(f"retiming would need {T:.1f} s for a {T_nom:.1f} s move (> {self.MAX_STRETCH:g}x): the path is not feasible within the torque/speed limits")
            return T, q

        self.last_law = None
        if self.TIME_LAW == "topp":
            # #111: time-optimal parameterisation under torque / speed / slip / tip-over / near-contact limits (timelaw.py), jerk-smoothed; falls back to the min-jerk law on any failure
            try:
                from . import timelaw
                from .traj import VMAX as _VM
                t_old = None
                if os.environ.get("IK_LAW_COMPARE") == "1":
                    try:
                        t_old = float(retime(sp)[0])
                    except TorqueInfeasible:
                        t_old = None
                t_, q_, info = timelaw.plan(sp, S[-1], self._torque_model(), self._fk_pr, _VM, held=getattr(self, "held_info", None),
                                            clear_fn=(None if chk is None else (lambda qq: np.asarray(chk(qq)))), dt=self.dt, kind=getattr(self, "run_kind", None))
                info.update(T_minjerk=t_old, kind=getattr(self, "run_kind", "?"), tcp_len=float(tcp_len), held=getattr(self, "held_info", None) is not None)
                if float(t_[-1]) > self.TOPP_MAX_X_NOM * T_nom:       # a path whose gravity torque alone is near the budget leaves ~0.25 N.m of room: the profile crawls (87-126 s approaches seen in the 17-ply TOPP-only run): use the proven law, which refuses past MAX_STRETCH
                    raise RuntimeError(f"time law {float(t_[-1]):.1f} s is over {self.TOPP_MAX_X_NOM:g}x the nominal {T_nom:.1f} s")
                self.last_law = info
                self.law_log.append(info)
                self.last_torque_ratio = info["torque_util"]
                T, q = float(t_[-1]), q_
            except Exception as e:                                   # never let the new law make a move fail: the proven one
                self.law_log.append(dict(error=repr(e)[:200], kind=getattr(self, "run_kind", "?")))
                T, q = retime(sp)
        else:
            T, q = None, None
        try:
            if T is None:
                T, q = retime(sp)
        except TorqueInfeasible:
            if self.last_spline_fallback:
                raise
            # the smoothing spline's own accelerations may be what the torque check rejects: try the shape-preserving interpolant before refusing
            from scipy.interpolate import PchipInterpolator
            sp = PchipInterpolator(S, pts, axis=0)
            self.last_spline_fallback = True
            T, q = retime(sp)
        # the refusal above tolerates 0.01 rad beyond the range (a waypoint at the edge, the smoother's overshoot): the stream that is sent must not leave it (#258: the scorecard saw commands 0.43 deg past
        # the wrist-roll stop). Clamp the final stream, whichever interpolant produced it.
        q = np.array(q, float)
        q[:, :5] = np.clip(q[:, :5], lo, hi)
        if dry:
            return q                    # #568: the commanded stream this path would be sent as (every refusal above applies), without ticking the sim
        if __import__("os").environ.get("IK_STAGELOG"):
            print(f"STAGELOG run_mj: {len(pts)} waypoints, pan {pts[:, 0].min():.2f}..{pts[:, 0].max():.2f} | smoothed spline pan {sp(sdn)[:, 0].min():.2f}..{sp(sdn)[:, 0].max():.2f} "
                  f"(dev {getattr(self, 'last_spline_dev', -1):.2f}, fallback {getattr(self, 'last_spline_fallback', None)}) | after the time law pan {q[:, 0].min():.2f}..{q[:, 0].max():.2f} "
                  f"| T {T:.1f}s (nominal {T_nom:.1f}s) S {S[-1]:.2f} rows {len(q)}", flush=True)
        if len(q) > 4:                      # smoothness of the commanded stream (rad/s^3 over the five arm joints), logged for every executed trajectory under either time law
            jk = np.diff(q[:, :5], 3, axis=0) / self.dt ** 3
            self.run_log.append(dict(kind=getattr(self, "run_kind", "?"), T=float(T), tcp_len=float(tcp_len), rms_jerk=float(np.sqrt((jk ** 2).mean())), max_jerk=float(np.abs(jk).max()),
                                     law=self.TIME_LAW, held=getattr(self, "held_info", None) is not None, binding=(self.last_law or {}).get("binding")))
        Servo.stats["runs"] += 1
        Servo.stats["pchip"] += int(bool(self.last_spline_fallback))
        self.last_run = dict(T=float(T), L=float(L), tcp_len=float(tcp_len), tightened=int(getattr(self, 'last_tighten', 0)))
        clr = None
        if chk is not None:
            try:
                clr = np.asarray((getattr(self, "exec_check_pieces", None) or chk)(q))
            except Exception:
                clr = None
        clr_full = clr                      # per-tick planned clearance INCLUDING the floor (the real runner's pacing bound reads it through `cur_clr`)
        if clr is not None and getattr(self, "exec_check_pieces", None) is not None:
            try:
                clr_full = np.asarray(chk(q))
            except Exception:
                clr_full = None
        clr_pred = None
        pf = getattr(self, "pred_stream_fn", None)
        if pf is not None and chk is not None:           # the collision check on the servo-model-PREDICTED path (droop + lag), next to the commanded one
            try:
                clr_pred = np.asarray(chk(pf(q)))
            except Exception:
                clr_pred = None
        for i, row in enumerate(q[1:], 1):
            self.cur_clr_pred = np.nan if clr_pred is None else float(clr_pred[i])
            self.cur_clr = np.nan if clr_full is None else float(clr_full[i])
            self.tick(row)
            self._monitor(row, None if clr is None else clr[i])
        self.cur_clr = np.nan
        self.cur_clr_pred = np.nan

    def _fk_pr(self, q5):
        for a_, v in zip(self.rb["qadr"][:5], q5):
            self._kin_d.qpos[a_] = v
        mujoco.mj_kinematics(self.m, self._kin_d)
        return self._kin_d.site_xpos[self.rb["site"]].copy(), self._kin_d.xmat[self.rb["gbody"]].reshape(3, 3).copy()

    def _fk_tcp(self, q6):
        for a_, v in zip(self.rb["qadr"][:5], q6[:5]):
            self._kin_d.qpos[a_] = v
        mujoco.mj_kinematics(self.m, self._kin_d)
        return self._kin_d.site_xpos[self.rb["site"]].copy()

    @property
    def _kin_d(self):
        if getattr(self, "_kd", None) is None:
            self._kd = mujoco.MjData(self.m)
        return self._kd


    def _torque_model(self):
        if not self.TORQUE_LIMITED:
            return None
        if getattr(self, "_tm", None) is None:
            self._tm = TorqueModel(self.m, self.meta, self.k)
        return self._tm

    def wait(self, secs):
        for _ in range(int(secs / self.dt)):
            self.tick(self.q_cmd)


# Optional closed-form IK (issue #107): IK_SOLVER=closed makes Kin.solve try ik_closed.solve_closed_form first (numeric fallback).
import os as _os_ik  # noqa: E402
if _os_ik.environ.get("IK_SOLVER", "") == "closed":
    from . import ik_closed as _ik_closed  # noqa: E402
    _ik_closed.install(Kin)
elif _os_ik.environ.get("IK_SOLVER", "") == "numba":       # #367: the same damped-LS solver compiled with numba (ik_numba.py), 10-20x fewer seconds in ik_path; opt-in, import fails loudly without numba
    from . import ik_numba as _ik_numba  # noqa: E402
    _ik_numba.install(Kin)


if __import__("os").environ.get("IK_SPLINE_STATS"):
    import atexit as _ax
    _ax.register(lambda: print(f"SPLINE_STATS run_mj {Servo.stats['runs']} calls, {Servo.stats['pchip']} on the PCHIP fallback ({100.0 * Servo.stats['pchip'] / max(1, Servo.stats['runs']):.1f} %)", flush=True))
