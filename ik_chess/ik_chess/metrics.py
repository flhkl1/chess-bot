"""Motion statistics from the control ticks: duration, peak joint speed/acceleration of the *commanded* path
(the quantity the real servo would be asked to follow) and of the measured joints."""
from __future__ import annotations

import numpy as np


class MotionStats:
    def __init__(self, srv):
        self.srv = srv
        self.t, self.qc, self.qm = [], [], []
        srv.hooks.append(self)

    def __call__(self, srv):
        self.t.append(srv.t)
        self.qc.append(srv.q_cmd[:5].copy())
        self.qm.append(srv.q()[:5].copy())

    def summary(self):
        t, qc, qm = np.array(self.t), np.array(self.qc), np.array(self.qm)
        if len(t) < 3:
            return {}
        dt = np.diff(t)[:, None]
        out = {"time_s": float(t[-1] - t[0] + dt[0, 0])}
        for k, q in (("cmd", qc), ("meas", qm)):
            v = np.diff(q, axis=0) / dt
            a = np.diff(v, axis=0) / dt[1:]
            out[f"peak_vel_{k}_rad_s"] = float(np.abs(v).max())
            out[f"peak_acc_{k}_rad_s2"] = float(np.abs(a).max())
            out[f"p95_acc_{k}_rad_s2"] = float(np.percentile(np.abs(a), 95))
        out["still_frac"] = float((np.abs(np.diff(qc, axis=0)).max(1) < 1e-5).mean())
        return out
