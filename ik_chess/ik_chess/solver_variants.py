"""Alternative `Kin.solve` implementations for MEASUREMENT (#367, ik_chess/scripts/eval_solvers.py). Nothing here is installed by default; `install(name)` / `use(name)` swap `Kin.solve` for a run.

* "fd":        the current solver (damped least squares, forward-difference Jacobian: 5 extra residual evaluations, each an `fk`, per iteration).
* "analytic":  the SAME damped-LS loop with the exact Jacobian of the same residual, from the model's own joint frames. For hinge joint i (world axis e_i, anchor c_i, both valid after `mj_kinematics`):
               d(TCP)/dq_i = e_i x (p - c_i) and d(a)/dq_i = e_i x a, d(j)/dq_i = e_i x j (the angular velocity of the gripper is e_i; this is what `mj_jacSite` returns for a chain of hinges).
               Chain rule for the residual rows: tilt = atan2(u, v) - t with u = a.rad, v = -a_z; heading = atan2(j_y, j_x) - yaw. One kinematics pass per trial point instead of six.
* "analytic_stall": "analytic" that stops iterating once the damping has grown past 1e4 (the step can no longer move q).
* "cf_seed":  the closed-form solution (when one exists within the limits) as the seed of the unchanged `fd` solve; flag-gated, default off.
* "closed":    `ik_closed.solve_tolerant` (the IK_SOLVER=closed path of issue #107, no numeric fallback).
"""
from __future__ import annotations

import numpy as np

from . import arm as _arm
from .arm import HI, LO, Kin

_ORIG = Kin.solve


def _joint_ids(kin):
    ids = getattr(kin, "_vj_ids", None)
    if ids is None:
        m = kin.m
        adr = {int(m.jnt_qposadr[j]): j for j in range(m.njnt)}
        ids = kin._vj_ids = [adr[int(a)] for a in kin.qa[:5]]
    return ids


def jacobian_analytic(kin, q5, p_t, rad, yaw_j, t):
    """-> (residual r (6,), Jacobian (6, 5), p, tilt err, heading err) of the solver's residual at q5 (the residual vector is exactly Kin.solve's: [(p - p_t) * 1000, tilt * 60, heading * 12])."""
    p, R = kin.fk(q5)
    d = kin.d
    a, j = -R[:, 2], -R[:, 0]
    jid = _joint_ids(kin)
    E = np.array([d.xaxis[i] for i in jid])
    C = np.array([d.xanchor[i] for i in jid])
    Jp = np.cross(E, p - C)                       # (5, 3)
    Da, Dj = np.cross(E, a), np.cross(E, j)
    u, v = a[0] * rad[0] + a[1] * rad[1], -a[2]
    dtl = (v * (Da[:, 0] * rad[0] + Da[:, 1] * rad[1]) - u * (-Da[:, 2])) / (u * u + v * v)
    dh = (j[0] * Dj[:, 1] - j[1] * Dj[:, 0]) / (j[0] ** 2 + j[1] ** 2)
    tl = np.arctan2(u, v) - t
    h = np.arctan2(j[1], j[0]) - yaw_j
    h = np.arctan2(np.sin(h), np.cos(h))
    r = np.concatenate([(p - p_t) * 1000.0, [tl * 60.0, h * 12.0]])
    J = np.vstack([Jp.T * 1000.0, dtl * 60.0, dh * 12.0])
    return r, J, p, tl, h


def solve_analytic(self, p, yaw_j, tilt_deg, q0, iters=40, tol=3e-4):
    p = np.asarray(p, float)
    t = np.deg2rad(tilt_deg)
    q = np.clip(np.asarray(q0, float), LO, HI)
    rad = p[:2] - self.pan_xy
    rad = rad / max(np.linalg.norm(rad), 1e-6)
    r, Jm, pp, tl, h = jacobian_analytic(self, q, p, rad, yaw_j, t)
    lam = 1e-2
    for _ in range(iters):
        if np.linalg.norm(pp - p) < tol and abs(tl) < 0.01 and abs(h) < 0.01:
            break
        step = np.linalg.solve(Jm.T @ Jm + lam * np.eye(5), -Jm.T @ r)
        qn = np.clip(q + np.clip(step, -0.3, 0.3), LO, HI)
        rn, Jn, ppn, tln, hn = jacobian_analytic(self, qn, p, rad, yaw_j, t)          # the Jacobian at the trial point: kept only when the step is accepted
        if rn @ rn < r @ r:
            q, r, Jm, pp, tl, h = qn, rn, Jn, ppn, tln, hn
            lam = max(lam * 0.5, 1e-6)
        else:
            lam *= 4
    return q, float(np.linalg.norm(pp - p)), float(abs(np.degrees(tl))), float(h)


LAM_STOP = 1e4


def solve_analytic_stall(self, p, yaw_j, tilt_deg, q0, iters=40, tol=3e-4):
    """solve_analytic plus an early exit: once the damping has grown past LAM_STOP (10 rejected steps in a row from 1e-2), the steps are tiny and q does not move, so the remaining iterations only repeat the
    failure. Measured, not assumed identical: the replay in eval_solvers.py counts every call whose acceptance differs from the fd solver."""
    p = np.asarray(p, float)
    t = np.deg2rad(tilt_deg)
    q = np.clip(np.asarray(q0, float), LO, HI)
    rad = p[:2] - self.pan_xy
    rad = rad / max(np.linalg.norm(rad), 1e-6)
    r, Jm, pp, tl, h = jacobian_analytic(self, q, p, rad, yaw_j, t)
    lam = 1e-2
    for _ in range(iters):
        if np.linalg.norm(pp - p) < tol and abs(tl) < 0.01 and abs(h) < 0.01:
            break
        if lam > LAM_STOP:
            break
        step = np.linalg.solve(Jm.T @ Jm + lam * np.eye(5), -Jm.T @ r)
        qn = np.clip(q + np.clip(step, -0.3, 0.3), LO, HI)
        rn, Jn, ppn, tln, hn = jacobian_analytic(self, qn, p, rad, yaw_j, t)
        if rn @ rn < r @ r:
            q, r, Jm, pp, tl, h = qn, rn, Jn, ppn, tln, hn
            lam = max(lam * 0.5, 1e-6)
        else:
            lam *= 4
    return q, float(np.linalg.norm(pp - p)), float(abs(np.degrees(tl))), float(h)


CF_OFFSETS = ((0.0, 0.0), (1.9, 0.0), (-1.9, 0.0), (0.0, 0.06), (0.0, -0.06), (1.9, 0.06), (1.9, -0.06), (-1.9, 0.06), (-1.9, -0.06))


def solve_cf_seed(self, p, yaw_j, tilt_deg, q0, iters=40, tol=3e-4):
    """Closed-form seeding (#367, OFF by default): when the closed form finds a pose within the joint limits at the target (exact pose first, then the corners of the acceptance band: 1.9 deg, 0.06 rad), the damped-LS
    solve starts from that solution instead of the caller's seed; otherwise from the caller's seed, exactly as today. The acceptance of the result is still the numeric solver's own. It CHANGES plans (a different start
    gives different converged joints and finds solutions the current seed does not), so it is an algorithm change to be judged with the planner's gate."""
    from . import ik_closed
    for dt, dy in CF_OFFSETS:
        r = ik_closed.solve_closed_form(self, p, yaw_j + dy, tilt_deg + dt, q0, lo=LO, hi=HI)
        if r is not None and r[1] < 1e-4:
            q0 = r[0]
            break
    return _ORIG(self, p, yaw_j, tilt_deg, q0, iters, tol)


def solve_cf_fallback(self, p, yaw_j, tilt_deg, q0, iters=40, tol=3e-4):
    """Closed-form seeding ONLY after a failed solve: the current solver runs first and its result stands when it is accepted (ik_path's test), so every solve accepted today is unchanged; a rejected one is retried
    from the closed-form solution (exact pose, then the band corners). Costs a second solve on a miss; flag-gated like cf_seed (#367, main's request 2026-11-30)."""
    r = _ORIG(self, p, yaw_j, tilt_deg, q0, iters, tol)
    if r[1] < 6e-4 and r[2] < 2.0 and abs(r[3]) < 0.07:
        return r
    r2 = solve_cf_seed(self, p, yaw_j, tilt_deg, q0, iters, tol)
    return r2 if (r2[1] < 6e-4 and r2[2] < 2.0 and abs(r2[3]) < 0.07) else r


def enable_cf_seed():
    """The opt-in switch (default: not installed): Kin.solve seeds from the closed form. `MOTION_CF_SEED=1 python -m ik_chess.motion_cache ...` calls this."""
    install("cf_seed")


def solve_closed(self, p, yaw_j, tilt_deg, q0, iters=40, tol=3e-4):
    from . import ik_closed
    return ik_closed.solve_tolerant(self, p, yaw_j, tilt_deg, q0)


VARIANTS = {"fd": _ORIG, "analytic": solve_analytic, "analytic_stall": solve_analytic_stall, "cf_seed": solve_cf_seed, "cf_fallback": solve_cf_fallback, "closed": solve_closed}


def install(name):
    Kin.solve = VARIANTS[name]


class use:
    """Context manager: `with use("analytic"): ...`"""

    def __init__(self, name):
        self.name = name

    def __enter__(self):
        self.old = Kin.solve
        install(self.name)

    def __exit__(self, *a):
        Kin.solve = self.old
