"""Carriage driver interface for the simul rail, its simulated and real implementations, and the closed-loop move_to (#220 milestones 1 and 2).

The rail is semi-accurate ON PURPOSE: the servo's encoder says where the SERVO is, not where the platform is. Belt slack (backlash), belt stretch (scale), slip and tooth skips put the platform several mm
off the encoder. The table's ChArUco boards give the true platform pose (table_localizer.py), so `move_to` closes the loop on the localiser:

    command, settle, localize, correct ... until |error| < tol_mm or max_tries.

It needs no calibration of the encoder-to-table offset: each correction is `measured error` in the table frame, turned into encoder units by `sign` (+1 when table x grows with the encoder), added to the
CURRENT encoder reading. A scale error just shows up as a smaller or larger step that the next try fixes.

Carriage interface (both implementations):  lo_mm, hi_mm, sign, x_enc_mm (read), goto_enc(x_mm) (blocking, settled), sleep(s).
RealCarriage wraps the existing STS3215 driver on an INJECTED bus and never opens a port by itself (the user's say-so is an explicit argument); tests use the simulated bus."""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from carriage_driver import Carriage, CarriageConfig, CarriageFault, LeRobotCarriageBus
from sim_servo_bus import FakeClock, SimServoBus
from table_localizer import LocalizationError, TableLocalizer


def LOOP_CFG(**kw) -> CarriageConfig:
    """The driver settings for closed-loop use: settle within 0.2 mm of the command (6 counts). The localiser does the fine work; demanding the 0.09 mm default only makes the servo hunt against static friction."""
    return CarriageConfig(**{"deadband_counts": 6, "v_min_mm_s": 12.0, **kw})


def LAYOUT_CFG(layout=None, **kw) -> CarriageConfig:
    """LOOP_CFG's closed-loop settings on the 10 ft table's driver numbers (stroke, home backoff, soft margin) read from hardware/simul_rail/layout_10ft_D.json (audit 2 B1): the real path and the planner use ONE range."""
    return CarriageConfig.for_layout(layout, **{"deadband_counts": 6, **kw})


class MoveFailed(RuntimeError):
    """closed_loop_move_to gave up (diverging, localiser unusable, or out of tries). `result` has the history."""

    def __init__(self, msg, result=None):
        super().__init__(msg)
        self.result = result


# ---- the belt / servo error model (simulation only) ------------------------------------------------------------------------------------------------------------------------------
@dataclass
class BeltErrorModel:
    """Servo-side position s (mm, what the encoder sees) -> true platform position c (mm along the rail).
      backlash_mm   total play in the belt clamps and pulley: the carriage follows the servo only after the play is taken up (dead-zone model), so a reversal loses backlash_mm.
      scale         belt stretch / effective pulley radius: c is multiplied by (1 + scale).
      slip_sigma    random-walk slip, mm per sqrt(meter) travelled by the servo.
      skip_per_m    expected tooth skips per meter travelled; each skips +-tooth_mm (the 2 mm GT2 pitch)."""
    backlash_mm: float = 0.6
    scale: float = 0.003
    slip_sigma: float = 0.6
    skip_per_m: float = 0.15
    tooth_mm: float = 2.0
    seed: int = 0
    play: float = field(init=False, default=0.0)
    slip: float = field(init=False, default=0.0)
    _s_last: float | None = field(init=False, default=None)

    def __post_init__(self):
        self.rng = np.random.default_rng(self.seed)

    def reset(self, s_mm: float):
        self._s_last, self.play, self.slip = float(s_mm), float(s_mm), 0.0

    def update(self, s_mm: float) -> float:
        """Advance with the servo-side position; returns the true carriage position."""
        s = float(s_mm)
        if self._s_last is None:
            self.reset(s)
        h = self.backlash_mm / 2.0
        if s - self.play > h:
            self.play = s - h
        elif s - self.play < -h:
            self.play = s + h
        dm = abs(s - self._s_last) / 1000.0
        if dm > 0:
            self.slip += float(self.rng.normal(0.0, self.slip_sigma * math.sqrt(dm)))
            if self.skip_per_m > 0 and self.rng.random() < min(1.0, self.skip_per_m * dm):
                self.slip += self.tooth_mm * float(self.rng.choice([-1.0, 1.0]))
        self._s_last = s
        return self.play * (1.0 + self.scale) + self.slip


# ---- implementations -------------------------------------------------------------------------------------------------------------------------------------------------------------
class _CarriageBase:
    sign: int = +1

    def __init__(self, car: Carriage, sign=+1):
        self.car, self.sign = car, int(sign)

    @property
    def lo_mm(self):
        return self.car.cfg.lo_mm

    @property
    def hi_mm(self):
        return self.car.cfg.hi_mm

    @property
    def x_enc_mm(self) -> float:
        self.car.refresh_position()
        return self.car.x_mm

    def goto_enc(self, x_mm: float) -> float:
        """Blocking move of the SERVO to encoder position x_mm (LimitError / CarriageFault propagate)."""
        self.car.move_to(x_mm)
        return self.car.run_until_settled()

    def sleep(self, s: float):
        """Wait s seconds WITHOUT starving the driver's watchdog: keep ticking (the servo holds its zero velocity)."""
        c = self.car
        t_end = c.clock() + s
        while c.clock() < t_end:
            c.tick()
            c.sleep(c.cfg.tick_s)

    def home(self, arm_stowed: bool):
        self.car.home(arm_stowed=arm_stowed)


class RealCarriage(_CarriageBase):
    """The STS3215 (ID 7) on the arm's Feetech bus. `bus` is an EXISTING LeRobotCarriageBus (or any object with read/write): construction writes the motor-protection registers via Carriage.start(), so
    it is only built when the user says so. `open()` additionally needs `user_approved=True`."""

    def __init__(self, bus, cfg: CarriageConfig | None = None, sign=+1, **clock_kw):
        car = Carriage(bus, cfg or LOOP_CFG(), **clock_kw)                 # clock / sleep injectable for tests on a mock bus
        car.start()
        super().__init__(car, sign)

    @classmethod
    def open(cls, port: str, servo_id: int = 7, *, user_approved: bool = False, **kw):
        if not user_approved:
            raise PermissionError("RealCarriage.open() talks to the real servo: pass user_approved=True only when the user has said so")
        return cls(LeRobotCarriageBus.open(port, servo_id), LAYOUT_CFG(servo_id=servo_id), **kw)       # the 10 ft table's stroke from the layout file, not the 2300 mm default


class SimCarriage(_CarriageBase):
    """The real driver on the simulated STS3215 bus, plus the belt error model. `true_x_mm` is the platform's real position along the rail in the rail frame (encoder frame plus the belt error);
    `table_x_mm` is the same in the table frame (what a perfect localiser sees): table = table_x0_mm + sign * true. `on_tick(true_x_mm)` lets a MuJoCo twin follow the platform."""

    def __init__(self, error: BeltErrorModel | None = None, *, sign=+1, table_x0_mm=0.0, x0_mm=300.0, cfg: CarriageConfig | None = None, on_tick=None, **bus_kw):
        self.bus = SimServoBus(x0_mm=x0_mm, **bus_kw)
        self.clk = FakeClock(self.bus)
        self.err = error if error is not None else BeltErrorModel()
        self.table_x0_mm, self.on_tick = float(table_x0_mm), on_tick
        self.true_x_mm = self.err.update(self.bus.x_mm)
        car = Carriage(self.bus, cfg or LOOP_CFG(), clock=self.clk, sleep=self._sleep)
        car.start()
        super().__init__(car, sign)
        car.home(arm_stowed=True)

    def _sleep(self, dt):
        self.clk.sleep(dt)
        self.true_x_mm = self.err.update(self.bus.x_mm)
        if self.on_tick is not None:
            self.on_tick(self.true_x_mm)

    @property
    def table_x_mm(self) -> float:
        return self.table_x0_mm + self.sign * self.true_x_mm

    def pose_truth(self):
        """(x_mm, y_mm, yaw_rad) for a GroundTruthLocalizer: the platform rides the rail, so y and yaw stay at their (here zero) rail values."""
        return (self.table_x_mm, 0.0, 0.0)


# ---- closed-loop move ------------------------------------------------------------------------------------------------------------------------------------------------------------
@dataclass
class MoveResult:
    converged: bool
    target_mm: float
    measured_mm: float                   # last localiser x (table frame)
    error_mm: float                      # target - measured, last
    tries: int
    history: list = field(default_factory=list)     # (enc_cmd_mm, measured_mm) per try
    y_mm: float = 0.0
    yaw_rad: float = 0.0
    elapsed_s: float = 0.0


def closed_loop_move_to(car, loc: TableLocalizer, target_mm: float, *, tol_mm=1.0, max_tries=8, max_sigma_mm=2.5, max_step_mm=30.0, agree_mm=2.0, settle_s=0.3, reversal_comp_mm=0.3,
                        raise_on_fail=True) -> MoveResult:
    """Drive the platform to target_mm (table frame, along the rail) to within tol_mm of what the localiser sees.

    * A pose whose x sigma exceeds max_sigma_mm (or a LocalizationError) is not used; two trusted poses must agree within max(agree_mm, 4 combined sigma) (an outlier is re-read), else the move fails: never act on a pose
      we do not trust.
    * The first move is the approach (any length); each later correction is clipped to max_step_mm. The command must stay inside the carriage's soft limits.
    * On a reversal of direction the command gets reversal_comp_mm extra to take up the belt's play.
    * Gives up (MoveFailed) when the error has not shrunk after two corrections in a row, or after max_tries corrections."""
    t0 = _now(car)
    res = MoveResult(False, float(target_mm), math.nan, math.nan, 0)
    last_dir = 0
    prev_err = math.inf
    worse = 0

    def read_one():
        try:
            p = loc.platform_pose()
        except LocalizationError:
            return None
        return p if np.isfinite(p.x_mm) and p.sigma_x_mm <= max_sigma_mm else None

    def measure():
        """Two trusted poses that agree to within agree_mm are averaged; a lone outlier (a mis-detected marker) never agrees with a good one. Up to 4 reads."""
        got = []
        for _ in range(4):
            p = read_one()
            if p is None:
                car.sleep(0.05)
                continue
            for q in got:
                if abs(p.x_mm - q.x_mm) <= max(agree_mm, 4.0 * math.sqrt(p.cov[0, 0] + q.cov[0, 0])):
                    return type(p)((p.x_mm + q.x_mm) / 2, (p.y_mm + q.y_mm) / 2, (p.yaw_rad + q.yaw_rad) / 2, (p.cov + q.cov) / 4)
            got.append(p)
        return None

    car.sleep(settle_s)
    for k in range(max_tries + 1):
        p = measure()
        if p is None:
            return _fail(res, "localiser gave no trusted platform pose", raise_on_fail, car, t0)
        res.measured_mm, res.error_mm, res.y_mm, res.yaw_rad = p.x_mm, target_mm - p.x_mm, p.y_mm, p.yaw_rad
        if abs(res.error_mm) < tol_mm:
            res.converged = True
            break
        if k == max_tries:
            return _fail(res, f"|error| {abs(res.error_mm):.2f} mm still above {tol_mm} mm after {max_tries} corrections", raise_on_fail, car, t0)
        worse = worse + 1 if abs(res.error_mm) >= prev_err - 0.05 and abs(res.error_mm) > tol_mm + 3.0 * p.sigma_x_mm else 0     # measurement noise alone is not divergence
        if worse >= 2:
            return _fail(res, f"error not shrinking ({abs(res.error_mm):.2f} mm)", raise_on_fail, car, t0)
        prev_err = abs(res.error_mm)
        step = car.sign * res.error_mm
        if res.tries > 0:                                   # the first move is the approach and may be long; refinements are slip-sized, so a wild one is clipped
            step = float(np.clip(step, -max_step_mm, max_step_mm))
        d = int(np.sign(step))
        enc = car.x_enc_mm
        cmd = enc + step + (reversal_comp_mm * d if last_dir and d != last_dir else 0.0)
        if not (car.lo_mm <= cmd <= car.hi_mm):
            return _fail(res, f"correction to encoder {cmd:.1f} mm leaves the soft limits [{car.lo_mm:.1f}, {car.hi_mm:.1f}]", raise_on_fail, car, t0)
        res.history.append((cmd, p.x_mm))
        car.goto_enc(cmd)
        car.sleep(settle_s)
        last_dir = d
        res.tries += 1
    res.elapsed_s = _now(car) - t0
    return res


def _now(car):
    return car.car.clock()


def _fail(res, why, raise_it, car, t0):
    res.elapsed_s = _now(car) - t0
    if raise_it:
        raise MoveFailed(why, res)
    return res


# ---- the planner's view of the carriage: closed loop on the localiser ---------------------------------------------------------------------------------------------------------------
class LoopRailAxis:
    """Drop-in for carriage_driver.RailAxis (what Skills.rail_driver talks to), but every goto is a closed-loop move on the localiser. Planner rail coordinate x_m (meters) maps to the table frame by
    `table_mm = origin_mm + 1000 * x_m` (origin_mm = the table x of the layout's rail coordinate 0; set it per board). `x_m` reports the LAST LOCALIZED position (the real system has no better truth);
    `on_tick(x_m)` is called every control period with the position the twin should follow (the platform's true position in the simulator)."""

    def __init__(self, car: SimCarriage, loc: TableLocalizer, origin_mm: float = 0.0, **move_kw):
        self.car, self.loc, self.origin_mm, self.move_kw = car, loc, float(origin_mm), move_kw
        self.last_mm = math.nan
        self.moves: list[MoveResult] = []

    @property
    def tick_s(self):
        return self.car.car.cfg.tick_s

    @property
    def x_m(self) -> float:
        if not math.isfinite(self.last_mm):
            self.refresh()
        return (self.last_mm - self.origin_mm) / 1000.0

    def refresh(self) -> float:
        self.last_mm = self.loc.platform_pose().x_mm
        return self.x_m

    def goto(self, x_m: float, on_tick=None) -> float:
        prev = self.car.on_tick
        if on_tick is not None:
            self.car.on_tick = lambda _true: on_tick((self.car.table_x_mm - self.origin_mm) / 1000.0)
        try:
            r = closed_loop_move_to(self.car, self.loc, self.origin_mm + 1000.0 * x_m, **self.move_kw)
        finally:
            self.car.on_tick = prev
        self.moves.append(r)
        self.last_mm = r.measured_mm
        return (r.measured_mm - self.origin_mm) / 1000.0
