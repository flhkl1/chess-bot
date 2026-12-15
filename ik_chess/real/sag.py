"""Sag pre-compensation (#141/#142): at P 16 the shoulder, elbow and wrist settle a few degrees short of their command under gravity (the real tip hung 7-11 mm LOW at hover: more than every grasp and descent
clearance). The standing lag of a position-controlled servo is proportional to the gravity torque it carries, so the command is the planned angle plus  gain_j * tau_gravity_j(q)  (fitted on the team's logs,
`scripts/nov21_sag_fit.py`). The gravity torque comes from the twin's MuJoCo model at the PLANNED configuration (the piece in the jaws is neglected: a few grams)."""
from __future__ import annotations

import numpy as np

JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")


class SagModel:
    def __init__(self, twin, gain_rad_per_nm=(0.0, 0.0, 0.0, 0.0, 0.0), fit_camera_kg=0.0):
        import mujoco
        self.mj = mujoco
        self.m = twin.w.m
        self.d = mujoco.MjData(self.m)
        self.d.qpos[:] = twin.w.d.qpos
        self.rb = twin.w.meta["robots"][0]
        self.dof = [int(self.m.jnt_dofadr[int(np.flatnonzero(self.m.jnt_qposadr == a)[0])]) for a in self.rb["qadr"][:5]]
        self.gain = np.asarray(gain_rad_per_nm, float)
        self.fit_camera_kg = float(fit_camera_kg)          # the camera mass the GAINS were fitted against (#314): lag() uses a model with this camera mass, whatever the twin's own camera mass is
        self._fit = None

    def _fit_model(self):
        """(model, data) the lag gains are defined on: a copy of the twin's model whose wrist-camera mass body (twin: 'wristmount_mass', estimate 35 g, bfaae43c) is set to fit_camera_kg. The twin's masses
        may change (they should follow the best estimate); the fitted gains must not silently change with them (#314: they did, and the hover test went red)."""
        if self._fit is None:
            import copy
            m = copy.copy(self.m)
            ids = [i for i in range(m.nbody) if "wristmount_mass" in (self.mj.mj_id2name(m, self.mj.mjtObj.mjOBJ_BODY, i) or "")]
            if ids:
                m.body_mass[ids[0]] = self.fit_camera_kg
                self.mj.mj_setConst(m, self.mj.MjData(m))
            self._fit = (m, self.mj.MjData(m))
        return self._fit

    def fit_gravity_torque(self, q5):
        """Joint torques (N m) of the model the lag gains were fitted on (camera mass fit_camera_kg), at q5."""
        m, d = self._fit_model()
        for a, v in zip(self.rb["qadr"][:5], np.asarray(q5, float)[:5]):
            d.qpos[a] = v
        d.qvel[:] = 0
        self.mj.mj_forward(m, d)
        return np.array([d.qfrc_bias[i] - d.qfrc_passive[i] for i in self.dof])     # what the servo holds: gravity minus passive forces (the long arm's shoulder spring)

    def gravity_torque(self, q5):
        """Joint torques (N m) the servos must supply to hold the arm still at q5 (zero velocity): gravity minus passive forces (springs)."""
        for a, v in zip(self.rb["qadr"][:5], np.asarray(q5, float)[:5]):
            self.d.qpos[a] = v
        self.d.qvel[:] = 0
        self.mj.mj_forward(self.m, self.d)
        return np.array([self.d.qfrc_bias[i] - self.d.qfrc_passive[i] for i in self.dof])     # gravity minus passive forces (the shoulder spring carries part of the long arm's lift load)

    def lag(self, q5):
        """Predicted standing lag (cmd - measured, rad) of each arm joint at configuration q5."""
        return self.gain * self.fit_gravity_torque(q5)

    def _tip(self, q5):
        for a, v in zip(self.rb["qadr"][:5], np.asarray(q5, float)[:5]):
            self.d.qpos[a] = v
        self.mj.mj_kinematics(self.m, self.d)
        return self.d.site_xpos[self.rb["site"]].copy()

    def _jac(self, q5):
        self._tip(q5)
        self.mj.mj_comPos(self.m, self.d)
        jp = np.zeros((3, self.m.nv))
        self.mj.mj_jacSite(self.m, self.d, jp, None, self.rb["site"])
        return jp[:, self.dof]

    def height_only_target_offset(self, q5, iters=3):
        """Joint offsets dq (lift, elbow) so that the tip, after the predicted sag, sits at the PLANNED height while keeping the radial position the uncompensated arm would have (the predicted
        sideways error is not corrected: the model's radial prediction is the weak part, 4.0 mm predicted against 1.5 mm measured on the held-out run)."""
        q5 = np.asarray(q5, float)[:5]
        lag = self.lag(q5)
        p_c = self._tip(q5)
        p_nat = self._tip(q5 - lag)                                # where the uncompensated arm ends
        pan = np.array([np.cos(q5[0] + np.pi / 2), np.sin(q5[0] + np.pi / 2), 0.0]) if False else None
        target = p_c.copy()
        target[:2] = p_nat[:2]                                     # horizontal position as without compensation, height as planned
        dq = np.zeros(5)
        for _ in range(iters):
            J = self._jac(q5 + dq)[:, [1, 2]]                      # lift, elbow
            err = target - self._tip(q5 + dq)
            dq[[1, 2]] += np.linalg.lstsq(J, err, rcond=None)[0]
        return dq + lag                                            # the command offset: reach that pose, plus the lag it will sag by

    def compensate(self, q6, lo=None, hi=None, mode="full"):
        """The command that should settle at q6: q6 + predicted lag ('full') or the height-only variant, kept inside [lo, hi] (6-vectors; a joint already outside, like the parking band, is left alone)."""
        q6 = np.asarray(q6, float)
        out = q6.copy()
        out[:5] = q6[:5] + (self.lag(q6[:5]) if mode == "full" else self.height_only_target_offset(q6[:5]))
        if lo is not None:
            for j in range(5):
                if lo[j] <= q6[j] <= hi[j]:
                    out[j] = min(max(out[j], lo[j]), hi[j])
                else:
                    out[j] = q6[j]
        return out
