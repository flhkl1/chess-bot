"""Sag pre-compensation (#141/#142): at P 16 the shoulder, elbow and wrist settle a few degrees short of their command under gravity (the real tip hung 7-11 mm LOW at hover: more than every grasp and descent
clearance). The standing lag of a position-controlled servo is proportional to the gravity torque it carries, so the command is the planned angle plus  gain_j * tau_gravity_j(q)  (fitted on the team's logs,
`scripts/nov21_sag_fit.py`). The gravity torque comes from the twin's MuJoCo model at the PLANNED configuration (the piece in the jaws is neglected: a few grams)."""
from __future__ import annotations

import numpy as np

JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")


class SagModel:
    def __init__(self, twin, gain_rad_per_nm=(0.0, 0.0, 0.0, 0.0, 0.0)):
        import mujoco
        self.mj = mujoco
        self.m = twin.w.m
        self.d = mujoco.MjData(self.m)
        self.d.qpos[:] = twin.w.d.qpos
        self.rb = twin.w.meta["robots"][0]
        self.dof = [int(self.m.jnt_dofadr[int(np.flatnonzero(self.m.jnt_qposadr == a)[0])]) for a in self.rb["qadr"][:5]]
        self.gain = np.asarray(gain_rad_per_nm, float)

    def gravity_torque(self, q5):
        """Joint torques (N m) that hold the arm still at q5 (zero velocity)."""
        for a, v in zip(self.rb["qadr"][:5], np.asarray(q5, float)[:5]):
            self.d.qpos[a] = v
        self.d.qvel[:] = 0
        self.mj.mj_forward(self.m, self.d)
        return np.array([self.d.qfrc_bias[i] for i in self.dof])

    def lag(self, q5):
        """Predicted standing lag (cmd - measured, rad) of each arm joint at configuration q5."""
        return self.gain * self.gravity_torque(q5)

    def compensate(self, q6, lo=None, hi=None):
        """The command that should settle at q6: q6 + predicted lag, kept inside [lo, hi] (6-vectors; a joint already outside, like the parking band, is left alone)."""
        q6 = np.asarray(q6, float)
        out = q6.copy()
        out[:5] = q6[:5] + self.lag(q6[:5])
        if lo is not None:
            for j in range(5):
                if lo[j] <= q6[j] <= hi[j]:
                    out[j] = min(max(out[j], lo[j]), hi[j])
                else:
                    out[j] = q6[j]
        return out
