"""Clearance-aware speed (#147): the real arm does not follow the commanded path near pieces (droop 3-13 mm at reach, a speed-dependent lag of 5-20 mm, 17-42 mm in the team's logs). So the planned path is not the real path where
it matters, unless the arm moves slowly there. This law time-scales each stretch of a plan so that the PREDICTED real deviation of the TCP and every distal geom off the commanded configuration (servo model: direction-
dependent gravity droop + a speed-dependent lag) stays under half the planned clearance along it; free space (large clearance) stays fast.

The droop does not depend on speed: where it alone is over half the clearance, no slowdown helps. Those ticks are reported (`unsafe_static`) and the plan must be refused or compensated, never "slowed enough".
The model is a fit to two logged sessions: its uncertainty is a parameter (`uncertainty`, default 1.5: the predicted deviation is multiplied by it), not an estimate."""
from __future__ import annotations

from dataclasses import dataclass, replace

import numpy as np

from .servo_model import DIR_GAIN, DIR_TAU


@dataclass
class SpeedReport:
    min_rate: float
    slowed_fraction: float
    unsafe_static_ticks: int
    worst_static_mm: float
    duration_before_s: float
    duration_after_s: float


def predicted_deviation_mm(traj, dt, gravity_torque, points_of, uncertainty=1.5, v_dead_dps=0.5):
    """Per tick: (static_mm, dyn_mm_at_planned_speed): the Cartesian deviation (TCP and distal geoms, max) of the predicted measured pose off the commanded one, split into the droop part (speed independent) and the speed part."""
    traj = np.asarray(traj, float)
    n = len(traj)
    k = max(3, int(0.4 / dt)) | 1
    v = np.gradient(traj[:, :5], dt, axis=0)
    v = np.apply_along_axis(lambda a: np.convolve(a, np.ones(k) / k, "same"), 0, v)
    d = np.ones(5)
    stat = np.zeros(n)
    dyn = np.zeros(n)
    for i in range(n):
        q = traj[i, :5]
        tau = gravity_torque(q)
        s_lag = np.zeros(5)
        d_lag = np.zeros(5)
        for j, (gu, gd) in DIR_GAIN.items():
            if abs(v[i, j]) > np.radians(v_dead_dps):
                d[j] = 1.0 if v[i, j] > 0 else -1.0
            up = d[j] > 0
            s_lag[j] = np.radians(gu if up else gd) * tau[j]
            d_lag[j] = DIR_TAU[j][0 if up else 1] * v[i, j]
        p0 = points_of(q)
        p1 = points_of(q - s_lag)
        p2 = points_of(q - s_lag - d_lag)
        stat[i] = 1000.0 * uncertainty * np.linalg.norm(p1 - p0, axis=1).max()
        dyn[i] = 1000.0 * uncertainty * np.linalg.norm(p2 - p1, axis=1).max()
    return stat, dyn


def clearance_aware_retime(plan, gravity_torque, points_of, uncertainty=1.5, min_rate=0.1, floor_mm=1.0, window=10, margin_frac=0.5):
    """-> (new_plan, SpeedReport). The path is unchanged; the ticks are re-spaced so that the predicted speed-dependent deviation fits what is left of margin_frac x the planned clearance after the droop. Needs plan.clear_m (m)."""
    traj = np.asarray(plan.traj, float)
    n = len(traj)
    clear = getattr(plan, "clear_m", None)
    if clear is None or n < 3:
        return plan, SpeedReport(1.0, 0.0, 0, 0.0, n * plan.dt, n * plan.dt)
    stat, dyn = predicted_deviation_mm(traj, plan.dt, gravity_torque, points_of, uncertainty)
    c = 1000.0 * np.asarray(clear, float)
    c = np.where(np.isfinite(c), c, 50.0)
    cw = np.array([c[max(0, i - window):i + window + 1].min() for i in range(n)])      # the tightest planned clearance within +-window ticks
    half = np.maximum(margin_frac * cw, floor_mm)
    budget = half - stat
    unsafe = budget <= 0
    rate = np.ones(n)
    need = dyn > 1e-6
    ok = need & ~unsafe
    rate[ok] = np.clip(budget[ok] / dyn[ok], min_rate, 1.0)
    rate[unsafe] = min_rate                                       # nothing helps: crawl, and report it
    rate = np.array([rate[max(0, i - window):i + window + 1].min() for i in range(n)])   # a slowdown starts before the tight stretch and ends after it
    # re-space the ticks: u advances by rate(u) per tick along the original path (index space)
    u, us = 0.0, [0.0]
    while u < n - 1 - 1e-9 and len(us) < 50 * n:
        u = min(n - 1.0, u + float(np.interp(u, np.arange(n), rate)))
        us.append(u)
    us = np.array(us)
    new_traj = np.stack([np.interp(us, np.arange(n), traj[:, j]) for j in range(traj.shape[1])], 1)
    ck = [(int(np.argmin(np.abs(us - i))), h, lb) for i, h, lb in plan.checkpoints]
    idx = np.minimum(np.round(us).astype(int), n - 1)
    new = replace(plan, traj=new_traj, checkpoints=ck, clear_m=np.asarray(clear)[idx],
                  kinds=None if getattr(plan, "kinds", None) is None else [plan.kinds[j] for j in idx])
    rep = SpeedReport(float(rate.min()), float((rate < 0.999).mean()), int(unsafe.sum()), float(stat[unsafe].max()) if unsafe.any() else 0.0, n * plan.dt, len(us) * plan.dt)
    return new, rep
