"""A simulated STS3215 on a belt carriage, speaking the same read(name) / write(name, value) register interface as carriage_driver.LeRobotCarriageBus (no hardware, no LeRobot).

Model (docs/SIMUL_RAIL.md 3g numbers): wheel (velocity) mode with an acceleration limit (Acceleration register x 100 counts/s2), a no-load speed cap of 3072 counts/s (45 rpm), a torque
limit (Torque_Limit/1000 of the 154 N peak at the 60T pulley), a carriage mass + viscous friction + Coulomb friction, a belt spring in series with a hard end stop at each end of the stroke
(a stiff spring: the carriage stalls against it), and a 12-bit encoder that wraps. Time is a fake clock that `sleep()` advances, so tests are exact and fast.

Fault injection: `fail_reads` (next N reads raise), `freeze` (encoder reports a stale value: a stuck/disconnected servo), `jump_counts` (encoder jumps: a bus glitch), `temp_c`."""
from __future__ import annotations

import math

COUNTS = 4096
F_PEAK_N = 154.0
V_NOLOAD_COUNTS_S = 3072.0


class FakeClock:
    def __init__(self, bus=None):
        self.t, self.bus = 0.0, bus

    def __call__(self):
        return self.t

    def sleep(self, dt):
        self.t += dt
        if self.bus is not None:
            self.bus.advance(dt)


class SimServoBus:
    def __init__(self, mm_per_turn=120.0, mass_kg=4.0, stop_lo_mm=-10.0, stop_hi_mm=2310.0, x0_mm=1000.0, friction_n=8.0, viscous_ns_m=20.0, start_raw_offset=1234,
                 stop_k_n_per_mm=200.0, slip_limit=None):
        self.mm_per_turn, self.mass, self.fric, self.visc = mm_per_turn, mass_kg, friction_n, viscous_ns_m
        self.stop_lo, self.stop_hi, self.stop_k = stop_lo_mm, stop_hi_mm, stop_k_n_per_mm
        self.x_mm, self.v_mm_s = x0_mm, 0.0               # TRUE belt position (mm) and speed
        self.raw_offset = start_raw_offset                # encoder count at belt position 0 (so the first reading is not special)
        self.regs = dict(Torque_Enable=0, Operating_Mode=0, Acceleration=0, Goal_Velocity=0, Torque_Limit=1000, Lock=1, Protection_Current=0, Max_Temperature_Limit=70, Present_Temperature=30)
        self.fail_reads, self.freeze, self.jump_counts, self.writes, self.t = 0, False, 0, [], 0.0
        self._frozen_raw = None
        self.force_n = 0.0
        self.max_stop_force_n = 0.0

    @property
    def counts_per_mm(self):
        return COUNTS / self.mm_per_turn

    def true_count(self):
        return self.raw_offset + self.x_mm * self.counts_per_mm

    # ---- register interface ---------------------------------------------------------------------------------------------------------------------------------------------------
    def read(self, name):
        if self.fail_reads > 0:
            self.fail_reads -= 1
            raise ConnectionError("no status packet")
        if name == "Present_Position":
            if self.freeze:
                if self._frozen_raw is None:
                    self._frozen_raw = int(self.true_count()) % COUNTS
                return self._frozen_raw
            raw = int(round(self.true_count())) + self.jump_counts
            self.jump_counts = 0
            return raw % COUNTS
        if name == "Present_Velocity":
            return int(round(self.v_mm_s * self.counts_per_mm))
        if name == "Present_Load":
            return int(min(1000, abs(self.force_n) / F_PEAK_N * 1000))
        if name == "Present_Current":
            return int(min(1000, abs(self.force_n) / F_PEAK_N * 415))
        return self.regs[name]

    def write(self, name, value):
        self.writes.append((self.t, name, int(value)))
        self.regs[name] = int(value)

    # ---- physics --------------------------------------------------------------------------------------------------------------------------------------------------------------------
    def advance(self, dt, sub=0.002):
        n = max(1, int(round(dt / sub)))
        h = dt / n
        for _ in range(n):
            self._step(h)
        self.t += dt

    def _step(self, h):
        r = self.regs
        on = r["Torque_Enable"] == 1 and r["Operating_Mode"] == 1
        cpm = self.counts_per_mm
        v_goal = max(-V_NOLOAD_COUNTS_S, min(V_NOLOAD_COUNTS_S, r["Goal_Velocity"])) / cpm if on else 0.0
        a_lim = (r["Acceleration"] * 100.0 / cpm) if r["Acceleration"] else 1e9
        f_max = F_PEAK_N * r["Torque_Limit"] / 1000.0
        # the servo's velocity loop: a stiff proportional force toward the goal, slew-limited by the acceleration register, clipped at the torque limit
        v_ref = self._v_ref = getattr(self, "_v_ref", 0.0)
        v_ref = min(max(v_goal, v_ref - a_lim * h), v_ref + a_lim * h) if on else self.v_mm_s
        self._v_ref = v_ref
        f_drive = max(-f_max, min(f_max, 1.5 * (v_ref - self.v_mm_s))) if on else 0.0     # 1.5 N per mm/s of error (stable at the 2 ms step for 4 kg)
        f_stop = 0.0
        if self.x_mm < self.stop_lo:
            f_stop = self.stop_k * (self.stop_lo - self.x_mm)
        elif self.x_mm > self.stop_hi:
            f_stop = -self.stop_k * (self.x_mm - self.stop_hi)
        self.max_stop_force_n = max(self.max_stop_force_n, abs(f_stop))
        f_res = -self.visc * self.v_mm_s / 1000.0
        f_net = f_drive + f_stop + f_res
        if abs(self.v_mm_s) < 1e-3 and abs(f_net) <= self.fric:
            self.v_mm_s = 0.0
        else:
            f_net -= math.copysign(self.fric, self.v_mm_s if abs(self.v_mm_s) > 1e-3 else f_net)
            self.v_mm_s += f_net / self.mass * h * 1000.0        # F/m is m/s2; x1000 for mm/s2
        self.x_mm += self.v_mm_s * h
        self.force_n = f_drive
