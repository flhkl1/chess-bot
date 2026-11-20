"""Conservative per-servo thermal model and rest-break scheduler (issues #111, #91). Pure numpy, no simulator.

Model (first order, one node per servo): C dT/dt = P_cu(t) - (T - T_amb) / R_th, with the copper loss P_cu = R_w * I(t)^2 and the winding current
proportional to the torque, I = I_stall * |tau| / tau_stall (+ a no-load current). Heating is therefore proportional to torque SQUARED, and the model has its own
heat-up and cool-down time constant tau_th = R_th * C. Torque history = the engine's inverse-dynamics torque (gravity + spring + inertia + damping, TorqueModel), per joint.

Parameter sources (WHICH ARE DATASHEET AND WHICH ARE ASSUMED; nothing here is measured on our servos yet):
  tau_stall 2.94 N.m and I_stall 2.7 A at 12 V ........ Feetech STS3215 (12 V, 30 kg.cm) listings (Seeed, DFRobot): "stall torque 30 kg.cm, stall current 2.7 A", rated torque 10 kg.cm.
  operating temperature -10..60 C ..................... same listings (the lowest published ceiling; the Feetech 'max temperature' register defaults to 70 C and cuts torque).
  R_w = 1.0 ohm ........................................ one retailer listing (Little Bird) for the 12 V motor; NOT confirmed against the official datasheet.
  R_th = 25 K/W, C = 19 J/K (tau_th = 8 min) ........... ASSUMED, chosen conservative: a small closed servo case in still air; at the rated torque (10 kg.cm, I = 0.9 A + no-load, P = 1.1 W) it
                                                          settles 28 K above ambient. They are to be REFIT on the real servo (hold-load test + cool-down, README of ik-teaches-vla).
  T_amb 25 C, T_protect 60 C, margin 15 C  ............. the planner keeps the PREDICTED temperature below T_protect - margin = 45 C.
Everything is a field of ThermalParams; replace them with fitted values when the real log exists."""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np


@dataclass
class ThermalParams:
    tau_stall: float = 2.94          # N.m (datasheet)
    i_stall: float = 2.7             # A (datasheet listing)
    i_noload: float = 0.15           # A (assumed: electronics + friction, always on while torque is enabled)
    r_w: float = 1.0                 # ohm (retailer listing, unconfirmed)
    r_th: float = 25.0               # K/W (assumed)
    c_th: float = 19.0               # J/K (assumed)
    t_amb: float = 25.0              # C
    t_protect: float = 60.0          # C (datasheet operating ceiling)
    margin: float = 15.0             # C (README ik-teaches-vla: at least 15 C until checked on hardware)

    @property
    def t_limit(self):
        return self.t_protect - self.margin

    def power(self, tau):
        """Copper loss (W) at torque tau (N.m, any shape)."""
        i = self.i_noload + self.i_stall * np.abs(np.asarray(tau, float)) / self.tau_stall
        return self.r_w * i * i

    @property
    def tau_th(self):
        return self.r_th * self.c_th


def step(T, P, dt, p: ThermalParams):
    """Exact first-order update over dt with constant power P (any shape): T -> T_inf + (T - T_inf) exp(-dt/tau_th), T_inf = T_amb + R_th P."""
    t_inf = p.t_amb + p.r_th * np.asarray(P, float)
    return t_inf + (np.asarray(T, float) - t_inf) * np.exp(-dt / p.tau_th)


def simulate(tau_hist, dt, p: ThermalParams = None, T0=None):
    """tau_hist (N, J) torques sampled every dt -> temperatures (N, J) after each sample."""
    p = p or ThermalParams()
    tau_hist = np.asarray(tau_hist, float)
    T = np.full(tau_hist.shape[1], p.t_amb) if T0 is None else np.asarray(T0, float).copy()
    out = np.empty_like(tau_hist)
    for i, tau in enumerate(tau_hist):
        T = step(T, p.power(tau), dt, p)
        out[i] = T
    return out


def peak_after(T, tau_hist, dt, p: ThermalParams = None):
    """Hottest temperature (per joint) reached by the servo state T when the torque history tau_hist is applied next."""
    return simulate(tau_hist, dt, p, T0=T).max(0)


def rest_time(T, p: ThermalParams = None, rest_tau=None, target=None, max_s=3600.0):
    """Seconds of rest (arm parked, torque rest_tau per joint, default 0.1 x stall... see below) until every joint is at or below `target` (default t_limit - 5 C of headroom).
    Exact: solve T_inf + (T - T_inf) exp(-t/tau_th) = target per joint, max over joints."""
    p = p or ThermalParams()
    T = np.asarray(T, float)
    rest_tau = np.full_like(T, 0.1 * p.tau_stall) if rest_tau is None else np.asarray(rest_tau, float)
    target = p.t_limit - 5.0 if target is None else target
    t_inf = p.t_amb + p.r_th * p.power(rest_tau)
    t = 0.0
    for Ti, Tf in zip(T, t_inf):
        if Ti <= target:
            continue
        if Tf >= target:
            return max_s
        t = max(t, -p.tau_th * np.log((target - Tf) / (Ti - Tf)))
    return float(min(t, max_s))


class Governor:
    """Session-level duty-cycle governor: feed it the torque history of every executed move (`record`); before a move call `rest_before(next_tau)` with a
    conservative prediction of the next move's torque history, and sit out the returned seconds (simulated analytically: no physics ticks). Logs every break."""

    def __init__(self, p: ThermalParams = None, joints=5):
        self.p = p or ThermalParams()
        self.T = np.full(joints, self.p.t_amb)
        self.t = 0.0                  # session seconds (moves + breaks)
        self.breaks = []              # (session t, seconds, hottest joint temperature before the break, joint index)
        self.peak = self.T.copy()
        self.busy_s = 0.0
        self.infeasible = 0           # moves whose predicted peak exceeds the limit even from a cooled start (the move itself is too hot: slow it down / split it)

    def record(self, tau_hist, dt):
        tau_hist = np.asarray(tau_hist, float)
        for tau in tau_hist:
            self.T = step(self.T, self.p.power(tau), dt, self.p)
            self.peak = np.maximum(self.peak, self.T)
        self.t += dt * len(tau_hist)
        self.busy_s += dt * len(tau_hist)

    def idle(self, seconds, tau=None):
        tau = np.zeros_like(self.T) if tau is None else tau
        self.T = step(self.T, self.p.power(tau), seconds, self.p)
        self.t += seconds

    def rest_before(self, next_tau, dt):
        """Break (s) so that the PREDICTED peak of the next move stays at or below t_limit. 0.0 if none is needed."""
        pk = peak_after(self.T, next_tau, dt, self.p)
        if (pk <= self.p.t_limit).all():
            return 0.0
        j = int(np.argmax(pk))
        # cool to the largest start temperature that keeps the next move under the limit (bisect on the rest time; monotone)
        lo, hi = 0.0, 3600.0
        for _ in range(30):
            mid = 0.5 * (lo + hi)
            T = step(self.T, self.p.power(np.full_like(self.T, 0.1 * self.p.tau_stall)), mid, self.p)
            if (peak_after(T, next_tau, dt, self.p) <= self.p.t_limit).all():
                hi = mid
            else:
                lo = mid
        if hi >= 3599.0:
            self.infeasible += 1
        self.breaks.append((round(self.t, 1), round(hi, 1), round(float(self.T.max()), 1), j))
        self.idle(hi, np.full_like(self.T, 0.1 * self.p.tau_stall))
        return float(hi)
