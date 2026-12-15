"""Carriage driver for the simul rail (docs/SIMUL_RAIL.md 3h, issue #226): ONE more STS3215 on the arm's Feetech bus drives the carriage through a 60T GT2 pulley and a belt.

  mm_per_turn = 60 teeth x 2 mm = 120 mm of belt per servo turn; 4096 counts per turn -> 0.029 mm per count.

How it works (all of it host side, one `tick()` per control period, 50 Hz in real use):
  * the servo runs in WHEEL (velocity) mode (Operating_Mode 1). Its encoder is single-turn (12 bit), so the driver unwraps every reading into a signed multi-turn count; one reading
    may differ from the last by less than WRAP_AMBIGUITY counts (a quarter turn), otherwise the count could have aliased and the driver FAULTS and stops instead of guessing.
  * position control is a speed-limited, acceleration-limited approach: v_des = min(vmax, sqrt(2 a err), kp err), rate-limited by `accel` (plus the servo's own Acceleration register).
  * absolute position is lost at power-off, so `home()` stalls gently (low Torque_Limit) against the END OF TRAVEL, at low speed, and sets x = 0 there. It refuses unless the caller
    says the arm is stowed, gives up after the stroke + margin (never pushes forever), and is the only place stall detection acts.
  * soft limits (target refused outside; an excursion beyond them stops the carriage and faults), a watchdog (late ticks, consecutive bus failures, stale host), over-temperature.
  * Motor protection stays on at all times: Torque_Limit, Protection_Current, Max_Temperature_Limit are written at start-up and never relaxed except for the homing's LOWER limit.
  * Stall detection while moving is LOG-ONLY (user, 2026-11-23: "I prefer watching it fail rather than get killed"): it appends to `events` and the log, and changes nothing.

Never run on the real hardware without the user's say-so: nothing here opens a port unless `LeRobotCarriageBus` is constructed (it imports LeRobot lazily).
The register names are LeRobot's (lerobot/motors/feetech/tables.py), so the simulated bus in sim_servo_bus.py and the real one are interchangeable."""
from __future__ import annotations

import logging
import math
import time
from dataclasses import dataclass, field

COUNTS = 4096
WRAP_AMBIGUITY = COUNTS // 4          # a reading further than this from the last one is not trusted (could be a wrap or a dropout)

log = logging.getLogger("carriage")


class CarriageFault(RuntimeError):
    """The driver stopped the carriage: the message says why. `fault` on the driver keeps the first one until reset_fault()."""


class HomingFailed(CarriageFault):
    pass


class LimitError(ValueError):
    """A commanded position outside the soft limits (refused, nothing moved)."""


@dataclass
class CarriageConfig:
    servo_id: int = 7
    mm_per_turn: float = 120.0           # 60T GT2 pulley, 2 mm pitch
    direction: int = +1                  # +1: positive servo counts move the carriage toward +x
    stroke_mm: float = 2300.0            # home (x = 0) to the far end of travel
    soft_margin_mm: float = 20.0         # the far soft limit sits this far inside the far end: [0, stroke - margin] (the home stop is at x = -home_backoff_mm)
    v_max_mm_s: float = 80.0             # loaded belt speed is 60-70 mm/s (doc 3g); no-load 90
    accel_mm_s2: float = 400.0           # host ramp. The planner's carry hop uses 1 m/s2 (RAIL_A); the servo's own register is set to the same
    v_min_mm_s: float = 0.0              # creep floor (0 = off, the driver's default is unchanged; rail_carriage.LOOP_CFG sets 12 mm/s for closed-loop use): below this the belt's static friction beats a proportional command (sub-mm closed-loop corrections stalled); never more than the error covers in one tick
    kp_per_s: float = 4.0                # velocity per mm of error near the target
    deadband_counts: int = 2
    tick_s: float = 0.02
    # motor protection (always on)
    torque_limit: int = 600              # of 1000, normal moves (stall is 2.94 N.m; 600 = 1.8 N.m = 92 N at the pulley, the arm's fault stall is 50 N)
    protection_current: int = 400        # Protection_Current register units (6.5 mA): 2.6 A
    max_temperature_c: int = 65
    # homing
    home_toward: int = -1                # which way is the home end stop: -1 = toward decreasing x
    home_speed_mm_s: float = 15.0
    home_torque_limit: int = 200         # of 1000: gentle, a stall at 20% (0.6 N.m = 31 N at the belt)
    home_backoff_mm: float = 10.0        # after the stall, x = 0 is defined this far from the stop
    home_stall_s: float = 0.6            # no motion for this long at low speed = against the stop
    home_margin_mm: float = 150.0        # give up after stroke + this much
    # watchdog
    watchdog_s: float = 0.25             # a tick later than this after the last one, or this long without a good read, is a fault
    max_read_failures: int = 5
    # stall log (moving)
    stall_log_s: float = 1.0

    @classmethod
    def for_layout(cls, layout=None, **kw):
        """Config for the 10 ft option D table, from hardware/simul_rail/layout_10ft_D.json. The platform centre runs from c_lo to c_hi (stop + truck extent at both ends,
        `travel.platform_centre_x`); homing stalls at the c_lo stop and defines x = 0 `home_backoff_mm` away from it, so the far stop is at x = (c_hi - c_lo) - home_backoff_mm = stroke_mm
        and platform_centre_x = c_lo + home_backoff_mm + x. The default stroke_mm (2300) is the old 8 ft number."""
        import json
        from pathlib import Path
        lay = layout if isinstance(layout, dict) else json.loads(Path(layout or Path(__file__).resolve().parents[2] / "hardware" / "simul_rail" / "layout_10ft_D.json").read_text())
        c_lo, c_hi = lay["travel"]["platform_centre_x"]
        drv = lay["travel"].get("driver", {})
        kw.setdefault("home_backoff_mm", float(drv.get("home_backoff_mm", cls.home_backoff_mm)))              # the file is the one source of the backoff and the far soft margin (audit 2 B1)
        kw.setdefault("soft_margin_mm", float(drv.get("far_soft_margin_mm", cls.soft_margin_mm)))
        return cls(stroke_mm=float(c_hi - c_lo - kw["home_backoff_mm"]), **kw)

    @property
    def counts_per_mm(self):
        return COUNTS / self.mm_per_turn

    @property
    def lo_mm(self):
        return 0.0                       # x = 0 is home_backoff_mm off the stop already

    @property
    def hi_mm(self):
        return self.stroke_mm - self.soft_margin_mm


@dataclass
class Event:
    t: float
    kind: str
    detail: str = ""


class LeRobotCarriageBus:
    """One STS3215 on a LeRobot FeetechMotorsBus. read(name) / write(name, value) with LeRobot's register names, raw (un-normalised) values; LeRobot decodes the sign-magnitude registers.

    Pass an EXISTING bus (the arm's, so the 7th servo shares its port: `bus = follower.bus`) after adding the motor with `bus.motors["carriage"] = Motor(id, "sts3215", MotorNormMode.RANGE_M100_100)`;
    or give a port and a new bus is opened. Nothing is constructed at import."""

    def __init__(self, bus, name="carriage"):
        self.bus, self.name = bus, name

    @classmethod
    def open(cls, port: str, servo_id: int):
        from lerobot.motors import Motor, MotorNormMode
        from lerobot.motors.feetech import FeetechMotorsBus
        bus = FeetechMotorsBus(port, {"carriage": Motor(servo_id, "sts3215", MotorNormMode.RANGE_M100_100)})
        bus.connect(handshake=False)
        return cls(bus)

    def read(self, reg: str) -> int:
        return int(self.bus.read(reg, self.name, normalize=False, num_retry=1))

    def write(self, reg: str, value: int) -> None:
        self.bus.write(reg, self.name, int(value), normalize=False, num_retry=1)


class Carriage:
    def __init__(self, bus, cfg: CarriageConfig | None = None, clock=time.monotonic, sleep=time.sleep):
        self.bus, self.cfg, self.clock, self.sleep = bus, cfg or CarriageConfig(), clock, sleep
        self.events: list[Event] = []
        self.fault: str | None = None
        self.homed = False
        self.reset_count()

    # ---- state ---------------------------------------------------------------------------------------------------------------------------------------------------------------
    def reset_count(self):
        self._raw_last: int | None = None
        self._turns = 0                      # integer number of wraps
        self._count = 0                      # unwrapped signed counts
        self._origin = 0                     # count at x = 0 (set by home())
        self._target_mm: float | None = None
        self._v_cmd = 0.0                    # mm/s, signed, last commanded
        self._last_tick: float | None = None
        self._last_good: float | None = None
        self._read_failures = 0
        self._still_since: float | None = None
        self._stall_logged = False
        self._temp_c = 0

    def _ev(self, kind, detail=""):
        e = Event(self.clock(), kind, detail)
        self.events.append(e)
        log.info("%s %s", kind, detail)

    @property
    def x_mm(self) -> float:
        return (self._count - self._origin) * self.cfg.direction / self.cfg.counts_per_mm

    @property
    def v_mm_s(self) -> float:
        return self._v_cmd

    @property
    def target_mm(self):
        return self._target_mm

    # ---- low level -----------------------------------------------------------------------------------------------------------------------------------------------------------
    def _unwrap(self, raw: int):
        raw = int(raw) % COUNTS
        if self._raw_last is None:
            self._raw_last, self._count = raw, raw
            return
        d = raw - self._raw_last
        d = (d + COUNTS // 2) % COUNTS - COUNTS // 2          # shortest signed step
        if abs(d) > WRAP_AMBIGUITY:
            self._stop(f"wrap ambiguity: encoder jumped {d:+d} counts in one tick (limit {WRAP_AMBIGUITY}); position no longer trusted")
            self.homed = False
            self._fault(f"wrap ambiguity ({d:+d} counts)")
        self._count += d
        self._raw_last = raw

    def refresh_position(self) -> bool:
        """Read the encoder now, WITHOUT writing anything to the servo (a frame check before a hop needs the live position, not the one cached at the last tick)."""
        return self._read_position()

    def _read_position(self) -> bool:
        try:
            self._unwrap(self.bus.read("Present_Position"))
        except CarriageFault:
            raise
        except Exception as e:  # noqa: BLE001 - a bus error of any kind is a failed read
            self._read_failures += 1
            self._ev("read_fail", f"{type(e).__name__}: {e} ({self._read_failures} in a row)")
            if self._read_failures >= self.cfg.max_read_failures:
                self._stop("bus: too many failed reads")
                self._fault(f"{self._read_failures} failed reads in a row")
            return False
        self._read_failures = 0
        self._last_good = self.clock()
        return True

    def _write_velocity(self, v_mm_s: float):
        c = self.cfg
        counts_s = int(round(v_mm_s * c.counts_per_mm * c.direction))
        self.bus.write("Goal_Velocity", counts_s)

    def _stop(self, why: str):
        """Zero the goal speed (torque stays on and holds). Best effort: the bus may be the problem."""
        self._v_cmd = 0.0
        self._target_mm = None
        try:
            self.bus.write("Goal_Velocity", 0)
        except Exception as e:  # noqa: BLE001
            self._ev("stop_write_failed", f"{type(e).__name__}: {e}")
        self._ev("stop", why)

    def _fault(self, why: str):
        if self.fault is None:
            self.fault = why
        raise CarriageFault(why)

    def reset_fault(self):
        self.fault = None
        self._read_failures = 0
        self._last_tick = None

    # ---- start-up ------------------------------------------------------------------------------------------------------------------------------------------------------------
    def start(self):
        """Write the motor protection and the mode, enable torque at speed 0. Reads the encoder so the count starts."""
        c = self.cfg
        b = self.bus
        b.write("Torque_Enable", 0)
        b.write("Lock", 0)
        b.write("Operating_Mode", 1)
        b.write("Max_Temperature_Limit", c.max_temperature_c)
        b.write("Protection_Current", c.protection_current)
        b.write("Torque_Limit", c.torque_limit)
        b.write("Acceleration", self._accel_reg(c.accel_mm_s2))
        b.write("Goal_Velocity", 0)
        b.write("Lock", 1)
        self.reset_count()
        self._read_position()
        if self._raw_last is None:
            raise CarriageFault("start: cannot read the encoder")
        b.write("Torque_Enable", 1)
        self.homed = False
        self._last_tick = self._last_good = self.clock()
        self._ev("start", f"raw {self._raw_last}")

    def _accel_reg(self, a_mm_s2):
        counts_s2 = a_mm_s2 * self.cfg.counts_per_mm
        return int(min(254, max(1, round(counts_s2 / 100.0))))      # the register's unit is 100 counts/s2 (0 = max)

    def release(self):
        """Torque off: the carriage freewheels (there is no brake)."""
        try:
            self.bus.write("Goal_Velocity", 0)
            self.bus.write("Torque_Enable", 0)
        finally:
            self._ev("release")

    # ---- one control period --------------------------------------------------------------------------------------------------------------------------------------------------
    def _check_watchdog(self, now):
        if self._last_tick is not None and now - self._last_tick > self.cfg.watchdog_s:
            late = now - self._last_tick
            self._stop(f"watchdog: tick {late:.3f} s after the last (limit {self.cfg.watchdog_s})")
            self._last_tick = now
            self._fault(f"watchdog: host late by {late:.3f} s")

    def watchdog(self):
        """Call from ANOTHER thread (or timer) as well: stops the carriage if the control loop has gone quiet."""
        now = self.clock()
        if self.fault is None and self._last_tick is not None and now - self._last_tick > self.cfg.watchdog_s and self._v_cmd != 0.0:
            self._stop(f"watchdog thread: no tick for {now - self._last_tick:.3f} s")
            self.fault = "watchdog: control loop silent"
            return True
        return False

    def tick(self):
        """Read, unwrap, check, command. Raises CarriageFault (after stopping) on a watchdog trip, a bus failure, a wrap ambiguity or a soft-limit excursion."""
        if self.fault:
            raise CarriageFault(f"faulted: {self.fault} (reset_fault() to clear)")
        c, now = self.cfg, self.clock()
        self._check_watchdog(now)
        self._last_tick = now
        if not self._read_position():
            return self.x_mm
        x = self.x_mm
        if self.homed and (x < c.lo_mm - 2.0 or x > c.hi_mm + 2.0) and self._v_cmd != 0.0 and (x - (c.lo_mm if x < c.lo_mm else c.hi_mm)) * self._v_cmd > 0:
            self._stop(f"soft limit: x = {x:.1f} mm outside [{c.lo_mm}, {c.hi_mm}] and still heading out")
            self._fault(f"soft limit excursion x = {x:.1f} mm")
        self._temperature_check()
        v = self._v_des(x)
        # rate limit
        dv = c.accel_mm_s2 * c.tick_s
        v = min(max(v, self._v_cmd - dv), self._v_cmd + dv)
        self._v_cmd = v
        self._write_velocity(v)
        self._log_stall(now, x)
        return x

    def _temperature_check(self):
        try:
            self._temp_c = self.bus.read("Present_Temperature")
        except Exception:  # noqa: BLE001
            return
        if self._temp_c >= self.cfg.max_temperature_c:
            self._stop(f"over-temperature {self._temp_c} C")
            self._fault(f"over-temperature {self._temp_c} C")

    def _v_des(self, x):
        c = self.cfg
        if self._target_mm is None:
            return 0.0
        err = self._target_mm - x
        if abs(err) * c.counts_per_mm <= c.deadband_counts:
            return 0.0
        mag = min(c.v_max_mm_s, math.sqrt(2.0 * c.accel_mm_s2 * abs(err)), c.kp_per_s * abs(err))
        mag = max(mag, min(c.v_min_mm_s, 0.8 * abs(err) / c.tick_s))
        return math.copysign(mag, err)

    def _log_stall(self, now, x):
        """LOG ONLY: commanded to move (> 5 mm/s) but the carriage has not moved for stall_log_s."""
        if abs(self._v_cmd) < 5.0 or self._moved_recently(x):
            self._still_since, self._stall_logged = None, False
            return
        if self._still_since is None:
            self._still_since = now
        elif now - self._still_since >= self.cfg.stall_log_s and not self._stall_logged:
            self._stall_logged = True
            self._ev("stall_suspected", f"x = {x:.1f} mm, commanded {self._v_cmd:+.1f} mm/s, no motion for {now - self._still_since:.2f} s (logged only, not acted on)")

    def _moved_recently(self, x):
        last = getattr(self, "_x_ref", None)
        if last is None or abs(x - last) * self.cfg.counts_per_mm > 3:
            self._x_ref = x
            return True
        return False

    # ---- motion --------------------------------------------------------------------------------------------------------------------------------------------------------------
    def move_to(self, x_mm: float):
        """Set the target (mm from home). Refused (LimitError) outside the soft limits or before homing. Does not block: call tick() or run_until_settled()."""
        if self.fault:
            raise CarriageFault(f"faulted: {self.fault}")
        if not self.homed:
            raise CarriageFault("not homed: absolute position unknown (call home() after every power-up)")
        c = self.cfg
        if not (c.lo_mm <= x_mm <= c.hi_mm):
            raise LimitError(f"x = {x_mm:.1f} mm outside the soft limits [{c.lo_mm:.1f}, {c.hi_mm:.1f}]")
        self._target_mm = float(x_mm)
        self._ev("goto", f"{x_mm:.1f} mm from {self.x_mm:.1f}")

    def settled(self) -> bool:
        c = self.cfg
        return self._target_mm is not None and abs(self._target_mm - self.x_mm) * c.counts_per_mm <= c.deadband_counts + 1 and abs(self._v_cmd) < 1.0

    def run_until_settled(self, timeout_s=None) -> float:
        """Blocking helper: tick at tick_s until the target is reached. timeout default: travel time x 2 + 5 s. Stops and raises CarriageFault on timeout."""
        c = self.cfg
        tgt = self._target_mm if self._target_mm is not None else self.x_mm
        if timeout_s is None:
            timeout_s = 2.0 * abs(tgt - self.x_mm) / c.v_max_mm_s + 5.0
        t_end = self.clock() + timeout_s
        while not self.settled():
            self.tick()
            if self.clock() > t_end:
                self._stop("timeout before reaching the target")
                self._fault(f"timeout ({timeout_s:.1f} s) moving to {tgt}")
            self.sleep(c.tick_s)
        return self.x_mm

    def stop(self):
        self._stop("stop() called")

    # ---- homing --------------------------------------------------------------------------------------------------------------------------------------------------------------
    def home(self, arm_stowed: bool):
        """Find x = 0 by a gentle stall against the END OF TRAVEL at home_toward.

        `arm_stowed` must be True (the caller asserts the arm is folded and clear of anything on the way: the carriage must hit the end stop, never the arm or a board).
        Sequence: low Torque_Limit, creep toward the stop at home_speed, declare the stop when the carriage has not moved for home_stall_s while pushing (and the load is up),
        stop, restore the normal Torque_Limit, back off home_backoff_mm and define that point as x = 0. Gives up (HomingFailed, carriage stopped) after stroke + margin of travel."""
        c = self.cfg
        if not arm_stowed:
            raise HomingFailed("refusing to home: the arm is not stowed (homing stalls against the end of travel, never the arm)")
        if self.fault:
            raise CarriageFault(f"faulted: {self.fault}")
        self.homed = False
        self._target_mm = None
        self.bus.write("Torque_Limit", c.home_torque_limit)
        if not self._read_position():
            raise HomingFailed("cannot read the encoder")
        start = self._count
        limit_counts = (c.stroke_mm + c.home_margin_mm) * c.counts_per_mm
        sign = c.home_toward                                # direction of x
        v_goal = sign * c.home_speed_mm_s
        still_since, x_ref = None, self._count
        self._ev("home_start", f"toward {sign:+d} at {c.home_speed_mm_s} mm/s, torque limit {c.home_torque_limit}")
        try:
            while True:
                now = self.clock()
                self._check_watchdog(now)
                self._last_tick = now
                if not self._read_position():
                    self.sleep(c.tick_s)
                    continue
                if abs(self._count - start) > limit_counts:
                    self._stop("home: travelled stroke + margin without finding the stop")
                    raise HomingFailed(f"no end stop within {c.stroke_mm + c.home_margin_mm:.0f} mm (belt slipping, wrong direction, or the stop is missing)")
                dv = c.accel_mm_s2 * c.tick_s
                self._v_cmd = min(max(v_goal, self._v_cmd - dv), self._v_cmd + dv)
                self._write_velocity(self._v_cmd)
                if abs(self._count - x_ref) > 3:
                    x_ref, still_since = self._count, None
                elif still_since is None:
                    still_since = now
                elif now - still_since >= c.home_stall_s and abs(self._v_cmd) >= 0.9 * c.home_speed_mm_s:
                    break
                self.sleep(c.tick_s)
        except CarriageFault:
            raise
        self._stop("home: end stop found")
        load = self._safe_read("Present_Load")
        self._ev("home_stall", f"at count {self._count}, load {load}")
        self.bus.write("Torque_Limit", c.torque_limit)       # back to the normal limit BEFORE moving off
        # back off to define x = 0
        stop_count = self._count
        self._origin = self._origin_for(stop_count, sign)
        self.homed = True
        self._target_mm = 0.0
        self.run_until_settled()
        self._ev("home_done", f"x = {self.x_mm:.2f} mm")
        return self.x_mm

    def _origin_for(self, stop_count, sign):
        """x = 0 is home_backoff_mm away from the stop, into the stroke. x increases away from the stop if sign < 0 (stop at the low end), toward it if sign > 0 (then the stop is at x = stroke)."""
        c = self.cfg
        if sign < 0:                                   # stop at x = -backoff  ->  x(stop) = -backoff
            return stop_count - round(-c.home_backoff_mm * c.counts_per_mm * c.direction)
        return stop_count - round((c.stroke_mm + c.home_backoff_mm) * c.counts_per_mm * c.direction)      # stop at x = stroke + backoff

    def _safe_read(self, reg):
        try:
            return self.bus.read(reg)
        except Exception:  # noqa: BLE001
            return None


class RailAxis:
    """What the planner's `rail_to` talks to (ik_chess Skills.rail_driver): the carriage in the planner's metres. `x0_m` is the planner's rail coordinate (metres from the layout base position) of
    the driver's home (x = 0); `sign` flips the direction when the driver's +x is the planner's -x. goto() blocks, calling on_tick(x_m) every control period so the twin can follow."""

    def __init__(self, carriage: Carriage, x0_m: float = 0.0, sign: int = +1):
        self.car, self.x0_m, self.sign = carriage, float(x0_m), int(sign)

    @classmethod
    def from_calibration(cls, carriage: Carriage, path):
        """Load the commissioning calibration: {"home_offset_m": planner x at the driver's home, "sign": +1/-1}. Homing defines the driver's zero; where that is on the layout's rail axis is
        measured once when the rail is built (docs/SIMUL_RAIL.md section 7) and kept in this file."""
        import json
        d = json.load(open(path))
        return cls(carriage, x0_m=float(d["home_offset_m"]), sign=int(d.get("sign", 1)))

    @property
    def tick_s(self):
        return self.car.cfg.tick_s

    @property
    def x_m(self) -> float:
        return self.x0_m + self.sign * self.car.x_mm / 1000.0

    def refresh(self) -> float:
        """The live carriage position in the planner's metres (a read only)."""
        self.car.refresh_position()
        return self.x_m

    def goto(self, x_m: float, on_tick=None) -> float:
        car = self.car
        car.move_to((x_m - self.x0_m) * self.sign * 1000.0)            # LimitError / CarriageFault propagate: the planner turns them into a Fail
        tgt = car._target_mm
        timeout = 2.0 * abs(tgt - car.x_mm) / car.cfg.v_max_mm_s + 5.0
        t_end = car.clock() + timeout
        while not car.settled():
            car.tick()
            if on_tick is not None:
                on_tick(self.x_m)
            car.sleep(car.cfg.tick_s)
            if car.clock() > t_end:
                car.stop()
                raise CarriageFault(f"timeout ({timeout:.1f} s) moving to {x_m:.3f} m")
        return self.x_m
