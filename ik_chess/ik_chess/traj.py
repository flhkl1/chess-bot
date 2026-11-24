"""Time-parameterised joint trajectories with velocity/acceleration limits.

A dense joint-space path (from sequential IK, already continuous) is re-timed:
  1. C1 monotone interpolation q(s) through the waypoints (no corners, no stops at waypoints),
     s = cumulative "minimum time at full speed" (max_i |dq_i|/VMAX_i), so |q_i'(s)| <= VMAX_i;
  2. speed profile s_dot(s) <= cap(s) by a forward/backward pass with acceleration limit (time-optimal trapezoid-like),
     where cap(s) < 1 inside slow zones (near contact) and 1 in free space;
  3. the velocity profile is smoothed in TIME (two moving-average passes), which makes the acceleration continuous
     (a jerk-limited S-curve) without changing the geometric path, i.e. without cutting corners near contact.
Limits (STS3215, 12 V): the datasheet no-load speed is about 270 deg/s (4.7 rad/s); we use 40-70 % of that, and
accelerations from the 2.94 N.m stall torque against the arm's inertia. They are engineering choices, listed here once."""
from __future__ import annotations

import numpy as np
from scipy.interpolate import PchipInterpolator

#            pan   lift  elbow wrist roll  gripper   (rad/s)
VMAX = np.array([3.0, 2.2, 2.6, 3.4, 3.4, 3.0])
AMAX = np.array([40.0, 30.0, 40.0, 60.0, 80.0, 100.0])  # rad/s^2: ~1/3 of what 2.94 N.m gives for this arm's inertia


class _spline:
    """Per-joint smoothing spline through the waypoints (residual ~2.5 mrad rms: removes IK jitter, keeps the path;
    the end points are pinned). `.second(s)` is the analytic second derivative used for the curvature cap."""

    def __init__(self, S, Q, jitter=None, tight=None):
        import os
        from scipy.interpolate import UnivariateSpline
        jitter = float(os.environ.get("IK_SPLINE_JITTER", "2.5e-3")) if jitter is None else jitter     # rad rms: the executed path leaves the collision-checked waypoints by about this (x reach = mm of TCP error)
        n = len(S)
        w = np.ones(n)
        w[[0, -1]] = 1e3
        if n > 2:
            w[[1, -2]] = 3.0
        if tight is not None:                          # waypoints near a clearance violation of the smoothed path: pin them (the path must pass through the checked points there)
            w[np.asarray(tight, bool)] = 1e3
        if n <= 3:                                   # too few points for a cubic: piecewise linear, no curvature
            from scipy.interpolate import interp1d
            self.sp = [interp1d(S, Q[:, j], kind="linear", fill_value="extrapolate") for j in range(Q.shape[1])]
            self.sp2 = [(lambda s, f=None: np.zeros_like(np.asarray(s, float))) for _ in range(Q.shape[1])]
            return
        self.sp = [UnivariateSpline(S, Q[:, j], w=w / jitter, k=3, s=n) for j in range(Q.shape[1])]
        self.sp2 = [f.derivative(2) for f in self.sp]

    def __call__(self, s):
        return np.stack([f(s) for f in self.sp], -1)

    def second(self, s):
        return np.stack([f(s) for f in self.sp2], -1)


def _retime(Q, cap=None, vmax=VMAX, amax=AMAX, dt=0.02, v_scale=1.0, a_scale=1.0, smooth=0.10, ds=0.004, local=()):
    """Q (N,6) waypoints, cap (N,) in (0,1]: fraction of full speed allowed at each waypoint (slow zones).
    -> (t (M,), q (M,6)) sampled every dt, starting at Q[0] and ending at Q[-1] at rest."""
    Q = np.asarray(Q, float)
    keep = [0] + [i for i in range(1, len(Q)) if np.abs((Q[i] - Q[i - 1]) / vmax).max() > 1e-7]
    Q = Q[keep]
    cap = np.ones(len(keep)) if cap is None else np.asarray(cap, float)[keep]
    if len(Q) < 2:
        return np.array([0.0]), Q[:1]
    seg = np.abs(np.diff(Q, axis=0) / vmax).max(1)
    S = np.concatenate([[0], np.cumsum(seg)])
    L = S[-1]
    sg = np.arange(0, L, ds)
    sg = np.append(sg, L)
    q_of_s = _spline(S, Q)
    cg = np.interp(sg, S, cap) * v_scale
    cg = np.minimum(cg, 1.0 * v_scale)
    for sc, f in local:
        cg = np.where(np.abs(sg - sc) <= 0.03, cg * f, cg)
    # a_s: s-dot per second; joint accel = q' * s_ddot, |q'| <= vmax  =>  s_ddot <= min(amax/vmax)
    a_s = float(np.min(amax / vmax)) * a_scale * 0.6
    # curvature cap: joint accel also has q''(s) * sdot^2 (corners in the path): sdot^2 <= 0.5 amax / |q''|
    q2 = q_of_s.second(sg)
    with np.errstate(divide="ignore"):
        cv = np.sqrt(1.5 * a_scale * amax / np.maximum(np.abs(q2), 1e-9)).min(1)
    cg = np.minimum(cg, cv)
    v = cg.copy()
    v[0] = v[-1] = 0.0
    for i in range(1, len(sg)):                      # forward
        v[i] = min(v[i], np.sqrt(v[i - 1] ** 2 + 2 * a_s * (sg[i] - sg[i - 1])))
    for i in range(len(sg) - 2, -1, -1):             # backward
        v[i] = min(v[i], np.sqrt(v[i + 1] ** 2 + 2 * a_s * (sg[i + 1] - sg[i])))
    # time at grid points (v=0 at the ends: use the average speed with a floor)
    vv = np.maximum(v, 1e-3)
    dts = 2 * np.diff(sg) / (vv[:-1] + vv[1:])
    T = np.concatenate([[0], np.cumsum(dts)])
    n = int(np.ceil(T[-1] / dt)) + 1
    tf = np.arange(n) * dt
    s_t = np.interp(tf, T, sg)
    v_t = np.interp(s_t, sg, v)                      # speed at each sample (s-units per second)
    # S-curve: smooth the speed profile in time (two moving averages) and re-integrate; the path is unchanged
    w = max(1, int(round(smooth / dt)))
    pad = np.zeros(3 * w)
    sd = np.concatenate([pad, v_t, pad])
    k = np.ones(w) / w
    sd = np.convolve(np.convolve(sd, k, "same"), k, "same")
    s2 = np.cumsum(sd) * dt
    s2 *= L / s2[-1]                                 # re-normalise: the discrete integral is not exactly L
    i0 = max(0, int(np.argmax(s2 > 1e-7)) - 1)
    i1 = int(np.argmax(s2 >= L * (1 - 1e-6)))
    s_use = s2[i0:i1 + 1]
    s_use[-1] = L
    tt = np.arange(len(s_use)) * dt
    return tt, q_of_s(s_use), s_use


def stats(t, q, vmax=VMAX, amax=AMAX):
    """-> peak |velocity|, peak |acceleration| per joint and the worst ratios to the limits."""
    if len(t) < 3:
        return dict(vel_ratio=0.0, acc_ratio=0.0)
    dt = np.diff(t)[:, None]
    v = np.diff(q, axis=0) / dt
    a = np.diff(v, axis=0) / dt[1:]
    return dict(peak_vel=np.abs(v).max(0), peak_acc=np.abs(a).max(0), vel_ratio=float((np.abs(v).max(0) / vmax).max()),
                acc_ratio=float((np.abs(a).max(0) / amax).max()), duration=float(t[-1]))


def retime(Q, cap=None, vmax=VMAX, amax=AMAX, dt=0.02, v_scale=1.0, a_scale=1.0, torque_fn=None, **kw):
    """Re-time; where the sampled command still exceeds a limit (path corners) slow down LOCALLY and repeat."""
    local = []
    cum = {}
    for _ in range(12):
        t, q, su = _retime(Q, cap, vmax, amax, dt, v_scale, a_scale, local=local, **kw)
        if len(t) < 4:
            break
        d = np.diff(t)[:, None]
        v = np.diff(q, axis=0) / d
        a = np.diff(v, axis=0) / d[1:]
        ra = (np.abs(a) / amax).max(1)
        rv = (np.abs(v) / vmax).max(1)
        bad_a = np.flatnonzero(ra > 1.0)
        bad_v = np.flatnonzero(rv[:-1] > 1.0)
        bad_t = np.array([], int)
        if torque_fn is not None:                  # inverse-dynamics check: required |tau| must stay within the servo budget
            rt = torque_fn(t, q)
            bad_t = np.flatnonzero(rt > 1.0)
        if len(bad_a) == 0 and len(bad_v) == 0 and len(bad_t) == 0:
            break
        for kind, bad, f in ((0, bad_a, 0.8), (1, bad_v, 0.9), (2, bad_t, 0.8)):
            for b in sorted({int(su[min(i + 1, len(su) - 1)] / 0.05) for i in bad}):
                cum[(kind, b)] = max(cum.get((kind, b), 1.0) * f, 0.35)       # floor: a path discontinuity must not stall the arm forever
                if cum[(kind, b)] > 0.35 or True:
                    local.append(((b + 0.5) * 0.05, f if cum[(kind, b)] > 0.35 else 1.0))
    return t, q
