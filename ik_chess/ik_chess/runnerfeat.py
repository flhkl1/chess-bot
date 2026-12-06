"""#478: the REAL RUNNER's compensation features, applied to the sim's command stream (IK_RUNNER_FEATURES=1), so the realistic servo can be tested with them ON vs OFF.
Source: ik_chess/real/replay.py + sag.py (Jack's branch, jack/long-arm-bringup), config calib/ik_real_long.json (sag_gain_rad_per_nm, grasp_trim, hold_gain, hold_correction_deg, hold_down_cap).
1. Sag feed-forward: command = plan + gain_j * tau_hold_j(plan)  (SagModel.compensate mode "full"; the shipped config uses mode "height", a lateral-preserving variant NOT reproduced here).
2. Droop trim incl. the grasp trim: while the plan HOLDS a pose, corr += hold_gain * (plan - measured), clipped to +-hold_correction_deg; kept (not integrated or bled) while only the jaw moves (the close);
   bled by 0.9 per tick while the arm moves; the correction never lowers the tip more than hold_down_cap. NOT reproduced: the load / convergence freeze guards (the sim has no load readout), the place trim.
This tests the closed-loop LOGIC against the realistic servo; its gains were fitted on the real arm, not on this sim."""
from __future__ import annotations

import json
import os
from pathlib import Path

import numpy as np

CALIB = Path(__file__).resolve().parents[2] / "calib" / "ik_real_long.json"


def enabled(arm_name="") -> bool:
    return os.environ.get("IK_RUNNER_FEATURES", "").strip().lower() in ("1", "on", "true") and str(arm_name).startswith("ext:")


class RunnerFeatures:
    def __init__(self):
        c = json.loads(CALIB.read_text()) if CALIB.exists() else {}
        self.gain = np.asarray(c.get("sag_gain_rad_per_nm", [0.0, 0.0227, 0.0325, 0.0582, 0.0]), float)
        self.hold_gain = float(c.get("hold_gain", 0.05))
        self.limit = np.deg2rad(float(c.get("hold_correction_deg", 4.0)))
        self.down_cap = float(c.get("hold_down_cap", 0.003))
        self.corr = np.zeros(5)
        self.prev = None

    def reset(self):
        self.corr[:] = 0.0
        self.prev = None

    def send(self, q6_plan, tau_hold, q_meas5, tcp_of):
        """q6_plan: the planned tick (6); tau_hold: holding torque at the plan (5, N m); q_meas5: the measured joints (planner frame); tcp_of(q5) -> xyz. -> the command q6 to send."""
        q6_plan = np.asarray(q6_plan, float)
        q5 = q6_plan[:5]
        prev = self.prev
        self.prev = q6_plan.copy()
        arm_holds = prev is not None and np.abs(q5 - prev[:5]).max() < 1e-6
        jaw_still = prev is None or abs(q6_plan[5] - prev[5]) < 1e-6
        send5 = q5 + self.gain * np.asarray(tau_hold, float)
        if arm_holds and jaw_still:
            self.corr = np.clip(self.corr + self.hold_gain * (q5 - np.asarray(q_meas5, float)), -self.limit, self.limit)
        elif not arm_holds:
            self.corr *= 0.9
        dz = float(tcp_of(send5 + self.corr)[2] - tcp_of(send5)[2])
        corr = self.corr * (self.down_cap / -dz) if dz < -self.down_cap else self.corr
        out = q6_plan.copy()
        out[:5] = send5 + corr
        return out
