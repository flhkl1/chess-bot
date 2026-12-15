"""#478 / #454 rows 4-6: the REAL STS3215 position loop as a layer between the planner's command and the sim's actuator.

The planner commands q (its plan). A real servo does not reach q: it stands off by a hysteresis (backlash + stiction growing with load), a P droop under the holding torque (1/Kp), and a velocity lag (the D term and
the 6 deg goal clamp), and it cannot move faster than the runner's per-joint speed cap. `RealServo.target(q5, tau5, dt)` returns the pose the real joints would be at; the sim's (stiff) actuator then tracks THAT pose, so
the tool lands where the real arm lands. The plan keeps q; `Servo._monitor` compares against the plan minus the model's own lag (the lag-referenced guard of #414 / #454 row 9), so a predictable lag is not a fault.

Physical parameters (`ServoConfig`): P per joint (the droop is 1/P: the STS3215 P coefficient 16 holds ~16 N.m/rad at the horn, 32 twice that), the 6 deg LeRobot goal clamp, per-joint speed caps.
Fit (scripts/fit_long_tracking.py on the four Dec 3 runs of Jack's long arm, 23 000 ticks, P 32 on lift + elbow, P 16 on flex, leave-one-run-out): lift / elbow / flex rms error 0.86 / 1.47 / 1.60 deg real vs
0.72 / 1.38 / 1.58 deg model, correlation 0.6-0.75 / 0.9 / 0.99 on the held-out run. The elbow droop came out at 0.49 x the P16 stock fit, as 1/P predicts (P 32 vs 16).
Dec 10 check (#615, 8 runs, 125 000 ticks of the real arm's joints.jsonl): wrist flex was over-predicted 1.7x (it was fitted at P 16; Dec 10 ran P 32), so flex is refitted on those runs (vel_tau 0.049 s, grav -0.021 rad/N.m); the other joints agree with the log. Still NOT validated: wrist flex under load beyond the Dec 10 moves, the lift droop sign (the shoulder spring carries most of the holding torque, the fit is weak there), anything faster than the Dec 3 speeds.
"""
from __future__ import annotations

import os
from dataclasses import dataclass, replace

import numpy as np


@dataclass(frozen=True)
class ServoConfig:
    p_gain: tuple = (16.0, 32.0, 32.0, 32.0, 16.0)          # STS3215 P coefficient per joint (pan, lift, elbow, flex, roll); today's long-arm config (Jack, 12-05: P32/D64 on lift, elbow, wrist flex)
    lead_deg: float = 6.0                                   # LeRobot max_relative_target: a goal is never more than this from the present position
    speed_cap_dps: tuple | None = None                      # None = the planner's own timing (the runner retimes to its caps; #454 row 6 is the timing law's). Real caps of 12-05: (60, 50, 50, 60, 86) (Jack's 8b1ee657); Dec 3: 12/12/12/25/40, then 25/20/20/40/60


# Dec 3 fit (long arm, lift + elbow at P 32, flex at P 16): rad per N.m, s, s, rad, rad per N.m
_FIT_P = (16.0, 32.0, 32.0, 32.0, 16.0)          # flex: refit at P 32 on the Dec 10 runs (#615), was P 16 on Dec 3
_LONG = dict(grav_rad_per_nm=(0.0, -0.03233556, 0.03134256, -0.021, 0.0), vel_tau_s=(0.08432082, 0.08862516, 0.06025791, 0.049, 0.0884018),
             vel_ema_s=(0.05, 0.1, 0.05, 0.05, 0.05), play0_rad=(0.008, 0.004, 0.012, 0.004, 0.004), play_per_nm=(0.0, 0.0, 0.0, 0.0, 0.0))


def tracking_params(arm_name: str, cfg: ServoConfig):
    """-> TrackingParams for this arm. Stock: FIT189 (stock SO-101 at P 16, Nov 21 runs). Long (ext:...): the Dec 3 fit, droop rescaled by fitted-P / configured-P per joint."""
    from real.servo_model import FIT189, TrackingParams
    if not str(arm_name).startswith("ext:"):
        return FIT189
    g = tuple(v * fp / p for v, fp, p in zip(_LONG["grav_rad_per_nm"], _FIT_P, cfg.p_gain))
    return TrackingParams(grav_rad_per_nm=g, vel_tau_s=_LONG["vel_tau_s"], vel_ema_s=_LONG["vel_ema_s"], play0_rad=_LONG["play0_rad"], play_per_nm=_LONG["play_per_nm"])


def enabled(arm_name="") -> bool:
    """IK_REAL_SERVO: "1" forces ON, "0" / "off" / "ideal" forces the old ideal servo (A/B). Unset = ON for every arm: the long arm's model is fitted on its Dec 3 runs, the stock arm's (FIT189) matches the Nov 21 stock runs
    (#478: 0.4-2.3 deg rms, held-out game) and the stock matrix failures it causes are the real Nov 21 failures (grasp miss, release dip)."""
    v = os.environ.get("IK_REAL_SERVO", "").strip().lower()
    return v not in ("0", "off", "ideal", "false")


def sag_ff_enabled(arm_name="") -> bool:
    """IK_SAG_FF (#617, #616; user 2026-12-15 "do it"): "0" / "off" / "false" = today's behavior exactly. Unset = ON for the long arm ("ext:..."): its servo model is the one fitted on the real arm
    (Dec 3 and Dec 10 runs). The stock arm keeps the plain model: its matrix cells were not part of this change."""
    v = os.environ.get("IK_SAG_FF", "").strip().lower()
    return v not in ("0", "off", "false") and str(arm_name).startswith("ext:")


class RealServo:
    def __init__(self, arm_name, cfg: ServoConfig | None = None, sag_ff=None):
        from real.servo_model import TrackingState
        self.sag_ff = sag_ff_enabled(arm_name) if sag_ff is None else bool(sag_ff)
        self.cfg = cfg or ServoConfig()
        self.state = TrackingState(tracking_params(arm_name, self.cfg))
        self.lead = np.deg2rad(self.cfg.lead_deg)
        self.cap = None if self.cfg.speed_cap_dps is None else np.deg2rad(np.asarray(self.cfg.speed_cap_dps, float))
        self.lag = np.zeros(5)
        self.pos = None

    def ff_offset(self, q5, tau5):
        """Sag feed-forward: what to add to the planned pose q5 so that the pose the model says the joints rest at is q5. The model rests a joint at stuck - grav * tau, where `stuck` is the play
        state (it follows the command only when the command leaves the band stuck +- h, h = play0 + play_per_nm |tau|). So the target for the play state is T = q5 + grav * tau, and the command that
        puts it there is T + h on the side it must be pushed from (T - h from above): exact at the next tick, with no iteration, because tau is the holding torque AT q5, the pose the joints then rest at.
        Assumption: the model, fitted to the real arm's cmd/meas streams (Dec 3 and Dec 10, see the docstring above), predicts the real arm's standing lag, so the same offset removes it on the arm.
        Not compensated: the weight of the held piece (a few grams at 0.3-0.5 m, under 0.1 N.m, not in the torque model) and the velocity lag (dynamic, zero at the grasp)."""
        g, _a, _tv, w0, w1 = self.state.p.arrays()
        tau5 = np.asarray(tau5, float)[:5]
        T = np.asarray(q5, float)[:5] + g * tau5
        stuck = self.state.stuck
        if stuck is None:
            return T - q5[:5]
        d = T - stuck
        h = w0 + w1 * np.abs(tau5)
        return T + np.where(np.abs(d) > 1e-5, np.sign(d), 0.0) * h - np.asarray(q5, float)[:5]

    def reset(self, q5):
        self.state.reset()
        self.pos = np.asarray(q5, float)[:5].copy()
        self.lag = np.zeros(5)

    def target(self, q5, tau5, dt):
        """The measured pose the real joints would hold for the planned q5 (rad): q - lag, slew-limited by the speed caps and never more than the goal clamp from the present pose."""
        q5 = np.asarray(q5, float)[:5]
        if self.pos is None:
            self.reset(q5)
        if self.sag_ff:
            qi = q5 + self.ff_offset(q5, tau5)
            want = qi - self.state.lag(qi, tau5, dt)
            self.lag = q5 - want          # the monitor's reference (plan minus lag) is the pose the joints are predicted to reach
        else:
            self.lag = self.state.lag(q5, tau5, dt)
            want = q5 - self.lag
        step = want - self.pos if self.cap is None else np.clip(want - self.pos, -self.cap * dt, self.cap * dt)
        goal = np.clip(self.pos + step, self.pos - self.lead, self.pos + self.lead)
        self.pos = goal
        return goal


def with_config(**kw) -> ServoConfig:
    return replace(ServoConfig(), **kw)
