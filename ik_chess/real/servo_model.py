"""Empirical model of the real STS3215 joints (stock SO-101, P 16, D 32, LeRobot `max_relative_target` 6 deg), fitted on the team's runs in runs/ (#141).

Fit (runs/test_20261121_131921, _132533, _133422; elbow and shoulder-lift, 0.5 s smoothed commanded speed v in deg/s, Present_Load in % of max):
    lag (cmd - present, deg) = -0.19 * load% + tau * v          tau = 0.09 s (elbow), 0.055 s (lift); rms residual 0.12-0.25 deg
i.e. about 5 % load costs 1 deg (the P gain) plus a velocity lag, flat with speed over 2.8-11.4 deg/s (the team's sweep: 4.0-4.3 deg).
The failed run (runs/20261121_130855, 23.8 deg/s commanded): the elbow followed to a lag of ~5 deg, then its speed collapsed to ~5.5 deg/s while the lag ran away to 21 deg. `stall_lag_deg` and
`stall_speed_dps` reproduce that; they come from ONE failing run, so they are a hypothesis (the team's 16.9 and 22.5 deg/s runs will confirm or move them), not a measurement of the mechanism.

NOT validated: any speed above the team's measured-pass speed (11.4 deg/s on the elbow). The model is for rehearsing the replayer and for sizing caps, not a licence to go faster."""
from __future__ import annotations

import math

import numpy as np


class ServoModel:
    def __init__(self, tau=(0.04, 0.055, 0.09, 0.06, 0.06), lead_deg=6.0, deg_per_load=0.19, stall_lag_deg=5.0, stall_speed_dps=5.5, stall_release_deg=3.0, accel_tau=0.05, overload_pct=80.0, overload_s=0.2, fall_dps=60.0):
        self.tau, self.lead = np.asarray(tau, float), np.deg2rad(lead_deg)
        self.k_load = np.deg2rad(deg_per_load)           # rad of standing lag per percent of load
        self.stall_lag, self.stall_v, self.stall_release = np.deg2rad(stall_lag_deg), np.deg2rad(stall_speed_dps), np.deg2rad(stall_release_deg)
        self.accel_tau = accel_tau
        self.overload_pct, self.overload_s, self.fall = overload_pct, overload_s, np.deg2rad(fall_dps)
        self.reset(np.zeros(5))

    def reset(self, q5):
        self.q = np.asarray(q5, float)[:5].copy()
        self.v = np.zeros(5)
        self.stalled = np.zeros(5, bool)
        self.over_t = np.zeros(5)                 # time each joint has spent above the overload threshold
        self.unloaded = np.zeros(5, bool)         # torque switched OFF by overload (stays off until a power cycle / re-enable)

    def step(self, cmd5, dt, load_pct=None):
        """Advance dt seconds towards the command (rad, 5 arm joints). load_pct: Present_Load in % of max per joint, signed as the servo reports it (the standing lag is -0.19 deg per %); 0 if unknown."""
        cmd5 = np.asarray(cmd5, float)[:5]
        load = np.zeros(5) if load_pct is None else np.asarray(load_pct, float)[:5]
        # overload: |load| >= overload_pct for overload_s switches that joint's torque OFF (Unloading_Condition includes overload; seen on the stock wrist at 92 deg/s, 2026-11-21): NOT a 20 % torque
        self._last_load = np.where(np.abs(load) > 0, load, getattr(self, '_last_load', np.zeros(5)))
        self.over_t = np.where(np.abs(load) >= self.overload_pct, self.over_t + dt, 0.0)
        self.unloaded |= self.over_t >= self.overload_s
        goal = self.q + np.clip(cmd5 - self.q, -self.lead, self.lead)        # LeRobot's lead clamp
        net = (goal - self.q) + self.k_load * load                           # the lag the servo must overcome to move: the commanded lead minus what gravity eats
        v_t = net / self.tau
        lag = np.abs(cmd5 - self.q)
        self.stalled = np.where(lag > self.stall_lag, True, np.where(lag < self.stall_release, False, self.stalled))
        v_t = np.where(self.stalled, np.sign(cmd5 - self.q) * np.minimum(np.abs(v_t), self.stall_v), v_t)
        a = 1.0 - np.exp(-dt / self.accel_tau)
        self.v += a * (v_t - self.v)
        if self.unloaded.any():          # a free joint falls with gravity (sign of the load: the load is the torque the servo was holding against)
            self.v = np.where(self.unloaded, -self.fall * np.sign(np.where(self._last_load == 0, 1.0, self._last_load)), self.v)
        self.q = self.q + self.v * dt
        return self.q.copy()


def model_driver(q0, load_pct=None, **kw):
    """A MockDriver whose joints follow ServoModel (lag, lead clamp, the stall) instead of an ideal first-order lag: for rehearsing the replayer and the pacing on the twin. Jaw: ideal."""
    from .driver import MockDriver

    class ModelDriver(MockDriver):
        def __init__(self):
            super().__init__(q0, lag=1.0, **kw)
            self.model = ServoModel(**({} if load_pct is None else {}))
            self.model.reset(np.asarray(q0, float)[:5])
            self.load = load_pct
            self.dt = 0.02

        def send_q(self, q6):
            q6 = np.asarray(q6, float)
            self.sent.append(q6.copy())
            self.cmd = q6
            qn = self.model.step(q6[:5], self.dt, self.load)
            self.q = np.append(qn, q6[5] if self.piece_jaw is None else max(q6[5], self.piece_jaw))

    return ModelDriver()


# ---- direction-dependent standing lag (fitted on the team's 15:47 and 16:01 relocate runs, scripts/nov21_servo_dyn_fit.py) -------------------------------------------------------------------------------
# lag = cmd - measured, per joint: lag = g_dir * tau_gravity + a_dir * v. Moving DOWN (v < 0) the gravity gain is 2.2-2.5x the one for moving UP (lift 4.3 vs 2.0, elbow 5.1 vs 2.05, wrist 6.6 vs 2.8 deg per N m) and the mean
# lag is -3.0 deg (lift, elbow): the arm sits BEYOND the command on the gravity side after a downward move (the overshoot that dragged the queen), while after an upward move it sits at the command.
DIR_GAIN = {1: (1.99, 4.33), 2: (2.05, 5.09), 3: (2.80, 6.56)}          # joint -> (up, down) deg per N m; REFIT 2026-11-21 on 16 committed runs (incl. the 18:15 leave-home): rms residual 0.4-1.0 deg, mean lag moving down -2.8 (lift), -2.9 (elbow), -1.6 (flex)
DIR_TAU = {1: (0.077, 0.099), 2: (0.064, 0.083), 3: (0.077, 0.074)}       # joint -> (up, down) s


def predicted_measured(traj, dt, gravity_torque, v_dead_dps=0.5, tracking=None):
    """Predicted MEASURED joint trajectory for a planned/commanded one (rad, (N, 6)): the lag of each of lift / elbow / wrist-flex from the direction-dependent model above. `gravity_torque(q5)` -> 5 joint torques (N m).
    The direction state is the sign of the last commanded motion beyond a dead band (a hold keeps the direction it arrived with). Fit on two runs of one session: a hypothesis for flagging, not a calibration."""
    traj = np.asarray(traj, float)
    n = len(traj)
    if tracking is not None:          # the fitted tracking model (hysteresis + droop + velocity lag), all five joints; the jaw is ideal
        out = traj.copy()
        gt = np.array([gravity_torque(q[:5]) for q in traj])
        out[:, :5] = traj[:, :5] - tracking_lag_series(np.arange(n) * dt, traj[:, :5], gt, tracking)
        return out
    k = max(3, int(0.4 / dt)) | 1
    v = np.gradient(traj[:, :5], dt, axis=0)
    v = np.apply_along_axis(lambda a: np.convolve(a, np.ones(k) / k, "same"), 0, v)
    out = traj.copy()
    d = np.ones(5)
    for i in range(n):
        tau = gravity_torque(traj[i, :5])
        for j, (gu, gd) in DIR_GAIN.items():
            if abs(v[i, j]) > np.radians(v_dead_dps):
                d[j] = 1.0 if v[i, j] > 0 else -1.0
            g = np.radians(gu if d[j] > 0 else gd)
            a = DIR_TAU[j][0 if d[j] > 0 else 1]
            out[i, j] = traj[i, j] - (g * tau[j] + a * v[i, j])
    return out


class LagPredictor:
    """Stateful, tick-by-tick version of `predicted_measured`: the standing lag (cmd - measured, rad) of lift / elbow / wrist-flex the real servos are expected to show at the PLANNED pose (direction-dependent gravity gain + speed term).
    The replayer's cross-track / pacing reference is `planned - lag` (the expected measured pose), so a drooping arm is not mistaken for a deviation, with the compensation on or off (with it on the command already carries the lag:
    the expected measured pose is the plan itself)."""

    def __init__(self, gravity_torque, dt, v_dead_dps=0.5, tracking=None):
        self.gt, self.dt, self.dead = gravity_torque, dt, np.radians(v_dead_dps)
        self.track = None if tracking is None else TrackingState(tracking)
        self.prev = None
        self.v = np.zeros(5)
        self.dir = np.ones(5)

    def lag(self, q5):
        q5 = np.asarray(q5, float)[:5]
        if self.track is not None:
            return self.track.lag(q5, self.gt(q5), self.dt)
        if self.prev is not None:
            self.v = 0.7 * self.v + 0.3 * (q5 - self.prev) / self.dt              # light smoothing, as the batch version's 0.4 s box filter
        self.prev = q5.copy()
        tau = self.gt(q5)
        out = np.zeros(5)
        for j, (gu, gd) in DIR_GAIN.items():
            if abs(self.v[j]) > self.dead:
                self.dir[j] = 1.0 if self.v[j] > 0 else -1.0
            up = self.dir[j] > 0
            out[j] = np.radians(gu if up else gd) * tau[j] + DIR_TAU[j][0 if up else 1] * self.v[j]
        return out


def sagging_driver(q0, gravity_torque, dt=0.02, compensation=None, tracking=None, **kw):
    """A MockDriver that sags like the real arm: the measured pose is the command minus the direction-dependent lag at that pose (the same model as `LagPredictor`, evaluated on the COMMAND the arm receives), with the jaw
    ideal. `compensation` (q6 -> q6) is not applied here: the replayer sends the compensated command and this driver droops it, as the real servos do."""
    from .driver import MockDriver

    class SaggingDriver(MockDriver):
        def __init__(self):
            super().__init__(q0, lag=1.0, **kw)
            self.pred = LagPredictor(gravity_torque, dt, tracking=tracking)

        def send_q(self, q6):
            q6 = np.asarray(q6, float)
            self.sent.append(q6.copy())
            self.cmd = q6
            q = q6.copy()
            q[:5] = q6[:5] - self.pred.lag(q6[:5])
            self.q = q

    return SaggingDriver()


# ======================================================================================================================================================================================================
# Servo TRACKING model fitted on the 27 logged real runs (#189).  command -> predicted MEASURED joints, per joint, causal, tick by tick.
#
#   v_j      = EMA(vel_ema_s[j]) of the backward difference of the command (time-based step, so it does not care that the logs run at 0.02 / 0.04 / 0.08 s)
#   h_j      = play0_rad[j] + play_per_nm[j] * |tau_j|                      half-width of the stick zone (rad): the measured joint stays put while the command moves inside +-h of it
#   p_j      = play operator:  p <- min(max(p, c - h), c + h)               where the joint is stuck (c - p is the hysteresis offset, +-h, sign = the direction of the last real motion)
#   lag_j    = (c_j - p_j)  +  grav_rad_per_nm[j] * tau_j  +  vel_tau_s[j] * v_j       (cmd - measured, rad)
#   measured = cmd - lag
#
# tau_j is the gravity torque (N m) the twin's MuJoCo model gives AT THE COMMANDED pose (it holds the arm still there).  Four physical effects, each with a clear mechanism:
#   grav_rad_per_nm  P-controller droop: the servo needs lag = tau / Kp, so this is 1 / Kp_eff (about 3.6 deg / N m = Kp_eff 16 N m/rad on lift, elbow and wrist flex).  Pan and roll carry no gravity: 0.
#   vel_tau_s        the velocity lag (the servo's internal PD with D = 32 and the 6 deg lead cap): lag = vel_tau * speed.  About 0.06 s.
#   play0_rad        gearbox backlash + deadband: the measured joint stays still until the command has moved this far.
#   play_per_nm      stiction that grows with the load (Coulomb friction in the gear train is proportional to the load it carries): the stick zone widens with |tau|.
# The hysteresis (play) REPLACES the old direction-dependent gravity gain (DIR_GAIN up / down, 2.2-2.5x): on the logs the up/down asymmetry of the lag at a given torque is a stick-zone effect, not a different gain, and the
# play operator fits better with FEWER parameters (see docs/SERVO_FIT.md).  NOT modelled: the lead cap (|cmd - measured| > 6 deg on under 1 % of clean rows, and a capped goal lead does not cap the lag), the
# overload cut-out and the stall (those are faults: ServoModel above), the jaw (contact dependent).
# ======================================================================================================================================================================================================
from dataclasses import dataclass


@dataclass(frozen=True)
class TrackingParams:
    grav_rad_per_nm: tuple = (0.0, 0.0, 0.0, 0.0, 0.0)
    vel_tau_s: tuple = (0.0, 0.0, 0.0, 0.0, 0.0)
    vel_ema_s: tuple = (0.1, 0.1, 0.1, 0.1, 0.1)
    play0_rad: tuple = (0.0, 0.0, 0.0, 0.0, 0.0)
    play_per_nm: tuple = (0.0, 0.0, 0.0, 0.0, 0.0)
    max_gap_s: float = 0.5                 # a step longer than this (a pause between plans) is treated as 0.5 s for the filters

    def arrays(self):
        return tuple(np.asarray(getattr(self, k), float) for k in ("grav_rad_per_nm", "vel_tau_s", "vel_ema_s", "play0_rad", "play_per_nm"))


class TrackingState:
    """Streaming form of the model: `lag(q5, tau5, dt)` -> the expected standing + dynamic lag (cmd - measured, rad) of the five arm joints at this tick. One instance per arm; `reset` between independent streams."""

    def __init__(self, params: TrackingParams):
        self.p = params
        self.reset()

    def reset(self):
        self.prev = None
        self.v = np.zeros(5)
        self.stuck = None

    def lag(self, q5, tau5, dt):
        g, a, tv, w0, w1 = self.p.arrays()
        q5 = np.asarray(q5, float)[:5]
        tau5 = np.asarray(tau5, float)[:5]
        if self.prev is None:
            self.stuck = q5.copy()
        else:
            dt = min(max(float(dt), 1e-4), self.p.max_gap_s)
            self.v = self.v + (1.0 - np.exp(-dt / tv)) * ((q5 - self.prev) / dt - self.v)
        self.prev = q5.copy()
        h = w0 + w1 * np.abs(tau5)
        self.stuck = np.minimum(np.maximum(self.stuck, q5 - h), q5 + h)
        return (q5 - self.stuck) + g * tau5 + a * self.v


def tracking_components(t, c, tau, vel_ema_s, play0, play_per_nm, max_gap_s=0.5):
    """One joint, scalar loops (fast): -> (hysteresis offset c - p, filtered command speed v), both (n,). lag = offset + grav * tau + vel_tau * v, so the fit can solve grav and vel_tau linearly."""
    n = len(t)
    c = np.asarray(c, float).tolist(); tau = np.asarray(tau, float).tolist(); t = np.asarray(t, float).tolist()
    off, vv = [0.0] * n, [0.0] * n
    p = c[0]
    v = 0.0
    for i in range(n):
        if i:
            dt = min(max(t[i] - t[i - 1], 1e-4), max_gap_s)
            v += (1.0 - math.exp(-dt / vel_ema_s)) * ((c[i] - c[i - 1]) / dt - v)
        h = play0 + play_per_nm * abs(tau[i])
        lo, hi = c[i] - h, c[i] + h
        p = lo if p < lo else (hi if p > hi else p)
        off[i], vv[i] = c[i] - p, v
    return np.array(off), np.array(vv)


def tracking_lag_series(t, cmd5, tau5, params: TrackingParams):
    """Batch form: lag (cmd - measured, rad, (n, 5)) of a command stream with sample times t (s, (n,)) and the gravity torque at each command pose tau5 (n, 5). The same arithmetic as TrackingState (tested equal)."""
    cmd5, tau5 = np.asarray(cmd5, float), np.asarray(tau5, float)
    g, a, tv, w0, w1 = params.arrays()
    out = np.zeros((len(t), 5))
    for j in range(5):
        off, v = tracking_components(t, cmd5[:, j], tau5[:, j], tv[j], w0[j], w1[j], params.max_gap_s)
        out[:, j] = off + g[j] * tau5[:, j] + a[j] * v
    return out


# Fitted on the 25 clean runs of runs/ EXCEPT the game 20261121_184503 (the held-out run of real/tests/test_servo_fit.py), by scripts/servo_fit.py (fold "game" of scripts/servo_fit_out/fit_full.json): per joint, the
# lag (cmd - measured) of every plan segment, outer search on (vel_ema_s, play0, play_per_nm), inner least squares on (grav, vel_tau). Held-out-by-group guard metrics: docs/SERVO_FIT.md.
FIT189 = TrackingParams(grav_rad_per_nm=(0.0, 0.061533, 0.063701, 0.06216, 0.0),
                        vel_tau_s=(0.06807, 0.058414, 0.051577, 0.071491, 0.071297),
                        vel_ema_s=(0.053362, 0.12574, 0.11328, 0.077413, 0.067118),
                        play0_rad=(0.0067663, 0.0055366, 0.0068184, 0.0040411, 0.005212),
                        play_per_nm=(0.0, 0.040309, 0.035426, 0.0383, 0.0))


# #538: the long arm's tracking model refitted on the 54 hover / leave-home / aborted plans of Jack's rig runs of 2026-12-06 / 12-07 (42 mm board, P 32 on lift / elbow / flex, joint caps 60/50/50/60/50 deg/s), by minimising the
# error of the replayer's own metric (the 1 s high-passed deviation at the TCP and every distal geom, mm) over the first 1.6 s of each plan. Velocity lag, stick width and the velocity filter are refitted; the gravity droop and the
# load-dependent stick are the Dec 3 values (high-passed away over a 1 s hover). Reproduce with ik_chess/scripts/stall_fit.py (fit + 5-fold held-out by run), numbers on the main twin: per-plan peak error rms 2.3 mm in-sample, 2.5 mm
# held out, bias -1.4 mm (it under-predicts), worst 7.3 mm. The three stalls measured 39.3 / 39.9 / 41.6 mm are predicted 34.5 / 33.9 / 41.6 mm. scripts/stall_replay.py replays every plan with it.
FIT_LONG_538 = TrackingParams(grav_rad_per_nm=(0.0, -0.03233556, 0.03134256, 0.01126707, 0.0), vel_tau_s=(0.0955, 0.0561, 0.0474, 0.0551, 0.1167), vel_ema_s=(0.052,) * 5,
                              play0_rad=(0.0021, 0.0076, 0.0203, 0.005, 0.0575), play_per_nm=(0.0, 0.0, 0.0, 0.04, 0.0))


def stall_servo_params(arm_name):
    """The tracking model the reach cap (timing.stall_scale) predicts the stall metric with: the refitted long-arm model for the long arm, FIT189 for the stock arm."""
    return FIT_LONG_538 if str(arm_name) != "stock" else FIT189


def tracking_params(name):
    """Config.servo_model -> TrackingParams or None: 'tracking' = FIT189 (default), 'dir_gain' = the older direction-dependent gain model (DIR_GAIN / DIR_TAU), kept for comparison."""
    if name == "tracking":
        return FIT189
    if name == "dir_gain":
        return None
    raise ValueError(f"servo_model must be 'tracking' or 'dir_gain', not {name!r}")


# ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------
# Reversal / stick feed-forward (#189): UNVALIDATED on the real arm, default OFF, not wired into the replayer. Inverts the tracking model so the PREDICTED measured pose equals the plan:
#   measured = p - grav * tau - vel_tau * v     (p = the stuck position of the play operator)  =>  the command must drag p to  P* = plan + grav * tau + vel_tau * v:
#   P* above p -> command P* + h, P* below p -> command P* - h (the whole stick zone is crossed at a direction reversal: a command step of 2 h, about 1-2 deg on lift / elbow / flex), P* = p -> hold the command.
# `gain` scales the stick zone used (0.5 = only half of it is compensated: robust to the true zone being narrower than fitted; the plant's residual is then at most (1 - gain) h on the side it overshoots).
# What it needs from the real arm: see docs/SERVO_FIT.md ("Reversal feed-forward").
# ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------
def reversal_feedforward(t, q5, tau5, params: TrackingParams, gain=1.0, dead_rad=np.radians(0.05)):
    """Command stream (rad, (n, 5)) that makes the fitted model's predicted measured pose follow q5 (the plan) with sample times t and gravity torque tau5 at the plan. Causal, tick by tick.
    Exact inversion of the model INCLUDING its velocity filter acting on the command itself (a command step of 2 h would otherwise excite the velocity-lag term): with v = (1-b) v_prev + b (c - c_prev)/dt, b = 1 - exp(-dt / vel_ema),
    c = q + grav tau + vel_tau v + s h  is linear in c."""
    g, a, tv, w0, w1 = params.arrays()
    q5, tau5, t = np.asarray(q5, float), np.asarray(tau5, float), np.asarray(t, float)
    n = len(t)
    out = np.zeros((n, 5))
    exact = a < 0.7 * tv
    v = np.zeros(5)                        # the model's filtered speed OF THE COMMAND
    vq = np.zeros(5)                       # filtered speed of the plan (to decide the side of the stick zone)
    p = None
    c_prev = None
    for i in range(n):
        if i:
            dt = min(max(t[i] - t[i - 1], 1e-4), params.max_gap_s)
            b = 1.0 - np.exp(-dt / tv)
            vq = vq + b * ((q5[i] - q5[i - 1]) / dt - vq)
        h = gain * (w0 + w1 * np.abs(tau5[i]))
        if p is None:
            p = q5[i] + g * tau5[i]
            c_prev = p.copy()
            out[i] = c_prev
            continue
        target0 = q5[i] + g * tau5[i] + a * vq
        d = target0 - p
        s = np.where(np.abs(d) < dead_rad, 0.0, np.sign(d))
        k = np.where(exact, a * b / dt, 0.0)                  # joints whose velocity lag is slower than their speed filter (a < 0.7 vel_ema): the exact inverse is stable; otherwise (pan, roll, near-flex) it is not (non-minimum phase): use the plan's speed
        c = (q5[i] + g * tau5[i] + np.where(exact, a * (1.0 - b) * v, a * vq) - k * c_prev + s * h) / (1.0 - k)
        c = np.where(s == 0.0, np.clip(c_prev, p - h, p + h), c)
        v = (1.0 - b) * v + b * (c - c_prev) / dt
        p = np.minimum(np.maximum(p, c - h), c + h)
        out[i], c_prev = c, c
    return out
