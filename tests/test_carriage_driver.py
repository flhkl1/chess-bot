"""STS3215 carriage driver (#226) against the simulated bus: multi-turn wrap counting, homing by stall, limits, watchdog, log-only stall detection, motor protection."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "robot"))
from carriage_driver import Carriage, CarriageConfig, CarriageFault, HomingFailed, LimitError, WRAP_AMBIGUITY  # noqa: E402
from sim_servo_bus import FakeClock, SimServoBus  # noqa: E402


def rig(x0=1000.0, cfg=None, **bus_kw):
    bus = SimServoBus(x0_mm=x0, **bus_kw)
    clk = FakeClock(bus)
    car = Carriage(bus, cfg or CarriageConfig(), clock=clk, sleep=clk.sleep)
    car.start()
    return bus, clk, car


def homed(**kw):
    bus, clk, car = rig(**kw)
    car.home(arm_stowed=True)
    return bus, clk, car


def test_start_writes_motor_protection_and_wheel_mode():
    bus, _, car = rig()
    r = bus.regs
    assert r["Operating_Mode"] == 1 and r["Torque_Enable"] == 1 and r["Goal_Velocity"] == 0
    assert r["Torque_Limit"] == car.cfg.torque_limit and r["Protection_Current"] == car.cfg.protection_current and r["Max_Temperature_Limit"] == car.cfg.max_temperature_c


def test_homing_stalls_gently_against_the_stop_and_defines_zero():
    bus, _, car = homed(x0=1000.0)
    assert car.homed and abs(car.x_mm) < 0.3
    assert abs(bus.x_mm - 0.0) < 1.0                       # x = 0 is 10 mm off the stop at -10
    # it pushed at the LOW torque limit and the stop saw at most 0.2 x 154 N plus a margin, never the normal 600
    assert bus.max_stop_force_n < 0.25 * 154
    assert bus.regs["Torque_Limit"] == car.cfg.torque_limit              # restored for normal moves
    assert any(e.kind == "home_stall" for e in car.events)


def test_homing_refused_unless_arm_stowed():
    bus, _, car = rig()
    with pytest.raises(HomingFailed):
        car.home(arm_stowed=False)
    assert not any(n == "Goal_Velocity" and v != 0 for _, n, v in bus.writes)       # nothing moved


def test_homing_gives_up_without_a_stop_and_stops():
    bus, clk, car = rig(x0=1000.0, stop_lo_mm=-1e6)         # no end stop anywhere
    car.cfg.stroke_mm, car.cfg.home_margin_mm = 200.0, 50.0
    with pytest.raises(HomingFailed):
        car.home(arm_stowed=True)
    assert bus.regs["Goal_Velocity"] == 0 and not car.homed
    assert bus.x_mm > 1000 - 400                             # gave up after about stroke + margin, did not run away


def test_move_requires_homing_and_respects_soft_limits():
    bus, clk, car = rig()
    with pytest.raises(CarriageFault):
        car.move_to(100)
    car.home(arm_stowed=True)
    for bad in (-1.0, car.cfg.hi_mm + 1):
        with pytest.raises(LimitError):
            car.move_to(bad)


@pytest.mark.parametrize("target", [250.0, 1300.0, 2250.0])
def test_multi_turn_moves_reach_target_within_a_count_or_two(target):
    """Many wraps: 2250 mm is 18.75 turns of the 12-bit encoder. True belt position (not the driver's belief) is checked."""
    bus, _, car = homed()
    base = bus.x_mm
    car.move_to(target)
    car.run_until_settled()
    assert abs(car.x_mm - target) < 0.15
    assert abs((bus.x_mm - base) - target) < 0.3, "driver believes it is at the target but the belt is elsewhere (lost wraps)"


def test_round_trip_across_the_whole_stroke_keeps_count():
    bus, _, car = homed()
    for t in (2200, 5, 2200, 100, 1500, 0):
        car.move_to(t)
        car.run_until_settled()
        assert abs(bus.x_mm - car.x_mm) < 1.5, "driver's x drifted from the true belt position"
        assert abs(car.x_mm - t) < 0.2
    assert abs(bus.x_mm) < 1.0 and abs(car._count - car._origin) < 8


def test_speed_and_acceleration_limits_hold():
    bus, clk, car = homed()
    car.move_to(900)
    vmax, amax, prev = 0.0, 0.0, car.v_mm_s
    t0 = clk()
    while not car.settled():
        car.tick()
        clk.sleep(car.cfg.tick_s)
        vmax = max(vmax, abs(car.v_mm_s))
        amax = max(amax, abs(car.v_mm_s - prev) / car.cfg.tick_s)
        prev = car.v_mm_s
        assert clk() - t0 < 60
    assert vmax <= car.cfg.v_max_mm_s + 1e-6
    assert amax <= car.cfg.accel_mm_s2 * 1.001
    assert 900 / car.cfg.v_max_mm_s < clk() - t0 < 900 / car.cfg.v_max_mm_s + 4        # took about distance / speed plus the ramps


def test_wrap_ambiguity_after_a_glitch_faults_and_stops():
    bus, clk, car = homed()
    car.move_to(500)
    car.tick(); clk.sleep(0.02)
    bus.jump_counts = WRAP_AMBIGUITY + 100
    with pytest.raises(CarriageFault, match="wrap"):
        car.tick()
    assert bus.regs["Goal_Velocity"] == 0 and not car.homed
    with pytest.raises(CarriageFault):
        car.tick()                                              # stays faulted until reset


def test_small_dropout_is_tolerated_but_many_failures_trip():
    bus, clk, car = homed()
    car.move_to(300)
    bus.fail_reads = 2
    for _ in range(3):
        car.tick(); clk.sleep(0.02)
    assert car.fault is None
    bus.fail_reads = 100
    with pytest.raises(CarriageFault, match="failed reads"):
        for _ in range(10):
            car.tick(); clk.sleep(0.02)
    assert bus.regs["Goal_Velocity"] == 0


def test_watchdog_trips_when_the_host_stalls():
    bus, clk, car = homed()
    car.move_to(800)
    car.tick(); clk.sleep(0.02)
    car.tick()
    assert bus.regs["Goal_Velocity"] != 0
    clk.sleep(1.0)                                              # host paused (GC, laptop sleep)
    assert car.watchdog()                                       # the watchdog THREAD path stops it without a tick
    assert bus.regs["Goal_Velocity"] == 0
    car.reset_fault()
    car.move_to(800)
    car.tick()
    clk.sleep(1.0)
    with pytest.raises(CarriageFault, match="watchdog"):          # the tick path
        car.tick()
    assert bus.regs["Goal_Velocity"] == 0


def test_soft_limit_excursion_stops_the_carriage():
    bus, clk, car = homed()
    car.move_to(2200)
    car.run_until_settled()
    car._target_mm = 2290.0                                     # corrupt the target past the soft limit (a bug upstream): the excursion guard must still stop it
    with pytest.raises(CarriageFault, match="soft limit"):
        for _ in range(2000):
            car.tick(); clk.sleep(0.02)
    assert car.x_mm < car.cfg.hi_mm + 15 and bus.regs["Goal_Velocity"] == 0


def test_stall_while_moving_is_logged_not_acted_on():
    """User rule: prefer watching it fail. A blocked carriage is logged; no fault, no torque cut, the protection limits stay."""
    bus, clk, car = homed()
    car.move_to(1000)
    car.run_until_settled()
    bus.freeze = True                                           # encoder stuck = carriage not moving though commanded (same signature as a blocked belt)
    car.move_to(1100)
    bus.freeze = False
    bus.stop_hi = bus.x_mm + 0.5; bus.stop_k = 1000.0           # a wall right ahead
    for _ in range(300):
        car.tick(); clk.sleep(0.02)
    assert any(e.kind == "stall_suspected" for e in car.events)
    assert car.fault is None and bus.regs["Torque_Enable"] == 1
    assert bus.regs["Torque_Limit"] == car.cfg.torque_limit


def test_over_temperature_stops():
    bus, clk, car = homed()
    car.move_to(500)
    bus.regs["Present_Temperature"] = 70
    with pytest.raises(CarriageFault, match="temperature"):
        car.tick()
    assert bus.regs["Goal_Velocity"] == 0


def test_reversed_direction_and_home_at_the_far_end():
    cfg = CarriageConfig(direction=-1, home_toward=+1, stroke_mm=300.0, soft_margin_mm=10.0, home_margin_mm=100.0)
    bus, clk, car = rig(x0=100.0, cfg=cfg, stop_hi_mm=290.0 + 10.0)      # stop at x = stroke + backoff (true belt 300), belt counts run the other way
    car.home(arm_stowed=True)
    assert abs(car.x_mm) < 0.3
    car.move_to(150.0)
    car.run_until_settled()
    assert abs(car.x_mm - 150.0) < 0.2
