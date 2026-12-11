"""Compiled `Kin.solve` (issue #367): the SAME algorithm as `arm.Kin.solve` (damped least squares on the residual [TCP position (mm), approach tilt x 60, jaw heading x 12], forward-difference Jacobian with
step 1e-5, lambda 1e-2 halved on an accepted step and x4 on a rejected one, steps clipped to 0.3 rad and the joint limits), compiled with numba. Selected with IK_SOLVER=numba (see arm.py).

What is different, and why plans change slightly:
  * forward kinematics is a product of exponentials of the model's joint axes, NOT a call into MuJoCo (numba cannot call it). The axes, anchors and the zero-pose of the TCP site and gripper frame are READ FROM THE LOADED
    MuJoCo MODEL of each `Kin` (stock, long, camera housing, rail: every arm uses its own model, no copied constants) and refreshed whenever the rail carriage moves. `check_fk` compares the two on random
    configurations (the tests do, tolerance 1e-9 m / 1e-9 rad; measured about 1e-15);
  * the 5x5 linear solve is an LU with partial pivoting written out, and the sums are plain loops, so results differ from the LAPACK/BLAS path in the last bits (median 1e-11 rad, measured on 50 k recorded calls).
No fastmath, no parallel threads: two runs are bit-identical. There is NO silent fallback: without numba this module raises at import, with the install command."""
from __future__ import annotations

import numpy as np

try:
    from numba import njit
except ImportError as e:                               # loud, never a silent fallback to the slow solver
    raise ImportError("IK_SOLVER=numba needs numba, which is not installed in this interpreter. Install it into the venv you run with: "
                      "uv pip install --python <venv>/bin/python numba==0.68.1   (or unset IK_SOLVER=numba to use the numeric solver)") from e

NUMBA_VERSION_PINNED = "0.68.1"
_arm = None            # ik_chess.arm, imported on first use: arm.py imports this module at its end when IK_SOLVER=numba, so importing it here would be circular


@njit(cache=True, fastmath=False)
def _rotv(w, th, v):
    c, s = np.cos(th), np.sin(th)
    d = w[0] * v[0] + w[1] * v[1] + w[2] * v[2]
    cx = np.array([w[1] * v[2] - w[2] * v[1], w[2] * v[0] - w[0] * v[2], w[0] * v[1] - w[1] * v[0]])
    return v * c + cx * s + w * (d * (1.0 - c))


@njit(cache=True, fastmath=False)
def _fk(q, AX, AN, p0, a0, j0):
    """(TCP position, approach axis, jaw axis) at the 5 joint angles q: the zero-pose vectors rotated about each joint axis, last joint first."""
    pp, a, j = p0.copy(), a0.copy(), j0.copy()
    for i in range(4, -1, -1):
        pp = AN[i] + _rotv(AX[i], q[i], pp - AN[i])
        a = _rotv(AX[i], q[i], a)
        j = _rotv(AX[i], q[i], j)
    return pp, a, j


@njit(cache=True, fastmath=False)
def _residual(q, AX, AN, p0, a0, j0, p, yaw, t, rad):
    pp, a, j = _fk(q, AX, AN, p0, a0, j0)
    h = np.arctan2(j[1], j[0]) - yaw
    h = np.arctan2(np.sin(h), np.cos(h))
    tl = np.arctan2(a[0] * rad[0] + a[1] * rad[1], -a[2]) - t
    r = np.empty(5)
    r[0] = (pp[0] - p[0]) * 1000.0
    r[1] = (pp[1] - p[1]) * 1000.0
    r[2] = (pp[2] - p[2]) * 1000.0
    r[3] = tl * 60.0
    r[4] = h * 12.0
    return r, pp, tl, h


@njit(cache=True, fastmath=False)
def _dot5(a, b):
    s = 0.0
    for i in range(5):
        s += a[i] * b[i]
    return s


@njit(cache=True, fastmath=False)
def _solve5(A, b):
    """Solve the 5x5 system A x = b by Gaussian elimination with partial pivoting (the normal equations are symmetric positive definite)."""
    n = 5
    M = A.copy()
    x = b.copy()
    for c in range(n):
        piv = c
        for r_ in range(c + 1, n):
            if abs(M[r_, c]) > abs(M[piv, c]):
                piv = r_
        if piv != c:
            for k in range(n):
                tmp = M[c, k]
                M[c, k] = M[piv, k]
                M[piv, k] = tmp
            tmp = x[c]
            x[c] = x[piv]
            x[piv] = tmp
        for r_ in range(c + 1, n):
            f = M[r_, c] / M[c, c]
            for k in range(c, n):
                M[r_, k] -= f * M[c, k]
            x[r_] -= f * x[c]
    for c in range(n - 1, -1, -1):
        s = x[c]
        for k in range(c + 1, n):
            s -= M[c, k] * x[k]
        x[c] = s / M[c, c]
    return x


@njit(cache=True, fastmath=False)
def _solve(p, yaw, tilt_deg, q0, iters, tol, LO, HI, pan, AX, AN, p0, a0, j0):
    t = tilt_deg * (np.pi / 180.0)
    q = np.minimum(np.maximum(q0, LO), HI)
    rad = p[:2] - pan
    nr = max(np.sqrt(rad[0] ** 2 + rad[1] ** 2), 1e-6)
    rad = rad / nr
    r, pp, tl, h = _residual(q, AX, AN, p0, a0, j0, p, yaw, t, rad)
    lam = 1e-2
    Jm = np.empty((5, 5))
    nres = 1                                   # residual evaluations, counted as arm.Kin.solve counts them (Kin.n_res): the planner's search budgets (#307) are in these units
    for _ in range(iters):
        dpos = np.sqrt((pp[0] - p[0]) ** 2 + (pp[1] - p[1]) ** 2 + (pp[2] - p[2]) ** 2)
        if dpos < tol and abs(tl) < 0.01 and abs(h) < 0.01:
            break
        nres += 6                              # 5 finite-difference residuals + the trial point
        for i in range(5):
            dq = q.copy()
            dq[i] += 1e-5
            ri = _residual(dq, AX, AN, p0, a0, j0, p, yaw, t, rad)[0]
            for k in range(5):
                Jm[k, i] = (ri[k] - r[k]) / 1e-5
        A = np.empty((5, 5))
        g = np.empty(5)
        for a_ in range(5):
            for b_ in range(5):
                acc = 0.0
                for k in range(5):
                    acc += Jm[k, a_] * Jm[k, b_]
                A[a_, b_] = acc + (lam if a_ == b_ else 0.0)
            acc = 0.0
            for k in range(5):
                acc += Jm[k, a_] * r[k]
            g[a_] = -acc
        step = _solve5(A, g)
        qn = np.minimum(np.maximum(q + np.minimum(np.maximum(step, -0.3), 0.3), LO), HI)
        rn, ppn, tln, hn = _residual(qn, AX, AN, p0, a0, j0, p, yaw, t, rad)
        if _dot5(rn, rn) < _dot5(r, r):
            q, r, pp, tl, h = qn, rn, ppn, tln, hn
            lam = max(lam * 0.5, 1e-6)
        else:
            lam *= 4
    return q, np.sqrt((pp[0] - p[0]) ** 2 + (pp[1] - p[1]) ** 2 + (pp[2] - p[2]) ** 2), abs(np.degrees(tl)), h, nres


def _joint_ids(kin):
    ids = getattr(kin, "_nb_jids", None)
    if ids is None:
        adr = {int(kin.m.jnt_qposadr[j]): j for j in range(kin.m.njnt)}
        ids = kin._nb_jids = [adr[int(a)] for a in kin.qa[:5]]
    return ids


def kin_constants(kin):
    """The chain constants of this `Kin`, read from its MuJoCo model at the current rail position: world axis and anchor of each of the 5 joints and the TCP / approach / jaw vectors at q = 0.
    Cached on the Kin and refreshed when the rail carriage position changes."""
    key = float(kin.rail_x)
    c = getattr(kin, "_nb_const", None)
    if c is not None and c[0] == key:
        return c
    p0, R0 = kin.fk(np.zeros(5))
    d = kin.d
    jid = _joint_ids(kin)
    AX = np.ascontiguousarray(np.array([d.xaxis[j] for j in jid], float))
    AN = np.ascontiguousarray(np.array([d.xanchor[j] for j in jid], float))
    c = kin._nb_const = (key, AX, AN, np.array(p0, float), np.ascontiguousarray(-R0[:, 2]), np.ascontiguousarray(-R0[:, 0]), np.array(kin.pan_xy, float))
    return c


def fk(kin, q5, consts=None):
    """(TCP position, approach axis, jaw axis) from the compiled chain: the counterpart of `Kin.tilt_yaw`."""
    c = consts or kin_constants(kin)
    return _fk(np.asarray(q5, float), c[1], c[2], c[3], c[4], c[5])


def check_fk(kin, qs, consts=None, tol=1e-9):
    """Largest difference between the compiled forward kinematics and MuJoCo's over the configurations `qs` (position m, axes unitless), and whether both are within `tol`."""
    worst = 0.0
    for q in qs:
        p, a, j = fk(kin, q, consts)
        pm, am, jm = kin.tilt_yaw(np.asarray(q, float))
        worst = max(worst, float(np.abs(p - pm).max()), float(np.abs(a - am).max()), float(np.abs(j - jm).max()))
    return worst, worst <= tol


def solve(self, p, yaw_j, tilt_deg, q0, iters=40, tol=3e-4):
    """Drop-in for `Kin.solve` -> (q5, pos_err_m, tilt_err_deg, yaw_err_rad)."""
    global _arm
    if _arm is None:
        from . import arm as _a
        _arm = _a
    c = kin_constants(self)
    q, e, te, h, nres = _solve(np.asarray(p, float), float(yaw_j), float(tilt_deg), np.asarray(q0, float), int(iters), float(tol), _arm.LO, _arm.HI, c[6], c[1], c[2], c[3], c[4], c[5])
    self.n_res += int(nres)               # the planner's evaluation budgets (Motion._work) count IK cost in these units; without it every IK search under numba would be unbudgeted (found by the gate, #367)
    return q, float(e), float(te), float(h)


def install(Kin):
    """Make `Kin.solve` the compiled solver (the numeric one stays available as `Kin.solve_numeric`)."""
    if getattr(Kin, "solve_numeric", None) is None:
        Kin.solve_numeric = Kin.solve
    Kin.solve = solve
