"""#228: the rail-aware planner's `rail_to` moves the carriage through the carriage driver (STS3215 driver on the simulated servo bus here; the real bus is the same register interface).
Run from ik_chess/ through dibs: python -m pytest tests/test_rail_driver_wiring.py -q  (a world is about 1.5 GB)"""
import gc
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src" / "robot"))
from carriage_driver import Carriage, CarriageConfig, RailAxis  # noqa: E402
from sim_servo_bus import FakeClock, SimServoBus  # noqa: E402
from ik_chess.motion import Fail, Skills  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402
from test_rail_planner import b_layout  # noqa: E402



@pytest.fixture(autouse=True)
def _hop_mechanics_use_follow_mode(monkeypatch):
    """These tests exercise the carriage HOP itself (driver, speed and acceleration limits, belt compliance) to arbitrary points. The planner's default is the fixed station (the carriage never moves
    during a move), so the explicit-target hop is the legacy 'follow' mode here."""
    monkeypatch.setattr(Skills, "RAIL_MODE", "follow")

def rig(stroke_mm=1600.0, offset_m=-0.8, park_mm=None):
    w = SimWorld(b_layout(True), seed=7, arm="ext:140,150", offset_frac=0.0)
    w.reset_arms()
    bus = SimServoBus(x0_mm=500.0)
    clk = FakeClock(bus)
    car = Carriage(bus, CarriageConfig(stroke_mm=stroke_mm), clock=clk, sleep=clk.sleep)
    car.start()
    car.home(arm_stowed=True)
    # planner x = driver x + home_offset: the driver's home is at planner x = offset_m. Park the carriage where the twin is (planner x = 0) unless told otherwise.
    car.move_to((-offset_m * 1000.0) if park_mm is None else park_mm)
    car.run_until_settled()
    mo = Skills(w, 0, log=None)
    mo.rail_driver = RailAxis(car, x0_m=offset_m)
    if park_mm is not None:
        w.set_rail(0, mo.rail_driver.x_m)                        # commissioning step: sync the twin to the driver after homing
    return w, mo, bus, car


def test_rail_to_moves_the_carriage_through_the_driver_and_the_twin_follows():
    w, mo, bus, car = rig()
    x_ax = mo.kin.pan0 + np.array([0.0, 0.3])                    # a point 0.3 m along the rail from the base
    mo.rail_to(x_ax)
    assert abs(car.x_mm / 1000 - (0.3 + 0.8)) < 0.001, car.x_mm   # the DRIVER moved (home is -0.8 m)
    assert abs(bus.x_mm - 1100.0) < 1.5                           # the simulated belt really went there
    assert abs(w.rail_x(0) - 0.3) < 0.003                         # and the twin's carriage joint followed the driver's reported x
    assert abs(mo.kin.rail_x - 0.3) < 0.003
    del w, mo; gc.collect()


def test_driver_time_follows_the_servo_profile_not_the_old_fast_one():
    w, mo, bus, car = rig()
    t0 = bus.t
    mo.rail_to(mo.kin.pan0 + np.array([0.0, 0.3]))
    T = bus.t - t0
    assert 0.3 / 0.08 < T < 0.3 / 0.08 + 5.0, f'T={T:.2f} s'   # 3.75 s at the 80 mm/s cap; measured 7.34 s with the P-controlled settle tail (the driver's kp 4/s)
    del w, mo; gc.collect()


def test_a_driver_fault_becomes_a_planner_fail_and_the_carriage_stops():
    w, mo, bus, car = rig()
    bus.fail_reads = 1000                                         # the bus dies mid-hop
    with pytest.raises(Fail, match="rail"):
        mo.rail_to(mo.kin.pan0 + np.array([0.0, 0.3]))
    assert bus.regs["Goal_Velocity"] == 0
    del w, mo; gc.collect()


def test_target_outside_the_driver_soft_limits_is_refused_not_clipped():
    w, mo, bus, car = rig(stroke_mm=900.0)                        # the driver's stroke is shorter than the planner's travel
    belt0 = bus.x_mm
    with pytest.raises(Fail, match="soft limits"):
        mo.rail_to(mo.kin.pan0 + np.array([0.0, 0.75]))
    assert abs(bus.x_mm - belt0) < 0.5, "nothing moved"
    del w, mo; gc.collect()


@pytest.mark.parametrize("offset_m,park_mm", [(-0.8, None), (-0.5, None), (-0.35, 200.0), (0.2, 150.0)])
def test_nonzero_home_offset_lands_at_the_planners_target(offset_m, park_mm):
    """Homing defines the driver's zero; planner x = driver x + home_offset. Whatever the offset and wherever the carriage is parked, a hop to planner x lands the TRUE belt there."""
    w, mo, bus, car = rig(offset_m=offset_m, park_mm=park_mm)
    start_planner = mo.rail_driver.x_m
    belt0 = bus.x_mm
    target_planner = 0.3
    mo.rail_to(mo.kin.pan0 + np.array([0.0, target_planner]))
    assert abs(w.rail_x(0) - target_planner) < 0.003, (w.rail_x(0), target_planner)
    assert abs(mo.rail_driver.x_m - target_planner) < 0.001
    assert abs((bus.x_mm - belt0) / 1000.0 - (target_planner - start_planner)) < 0.002          # the belt itself moved by the planner's difference
    del w, mo; gc.collect()


def test_wrong_home_offset_warns_loudly_and_still_moves_when_correction_is_off(monkeypatch):
    """IK_RAIL_CORRECT=0 (legacy log-only): a frame mismatch logs RAIL_FRAME_MISMATCH (both positions) and the hop proceeds. The default now CORRECTS (see the tests below)."""
    monkeypatch.setenv("IK_RAIL_CORRECT", "0")
    w, mo, bus, car = rig()
    log = []
    mo.log = log.append
    mo.rail_driver.x0_m += 0.1                                     # the calibration file disagrees with where the twin thinks the carriage is
    mo.rail_to(mo.kin.pan0 + np.array([0.0, 0.3]))
    warn = [m for m in log if "RAIL_FRAME_MISMATCH" in m]
    assert warn and "+0.100" in warn[0] and "0.000" in warn[0], log
    assert abs(mo.rail_driver.x_m - 0.3) < 0.001                  # it moved, to the target in the driver's (wrong) frame
    del w, mo; gc.collect()


def test_strict_mode_refuses_a_frame_mismatch_before_moving(monkeypatch):
    monkeypatch.setenv("IK_RAIL_STRICT", "1")
    w, mo, bus, car = rig()
    belt0, n_writes = bus.x_mm, len(bus.writes)
    mo.rail_driver.x0_m += 0.1
    with pytest.raises(Fail, match="RAIL_FRAME_MISMATCH"):
        mo.rail_to(mo.kin.pan0 + np.array([0.0, 0.3]))
    assert bus.x_mm == belt0 and len(bus.writes) == n_writes, "strict mode must refuse before any motion or any write to the servo"
    del w, mo; gc.collect()


def test_calibration_file_roundtrip(tmp_path):
    import json
    p = tmp_path / "rail_axis.json"
    p.write_text(json.dumps({"home_offset_m": -0.35, "sign": -1}))
    bus = SimServoBus(); clk = FakeClock(bus)
    ax = RailAxis.from_calibration(Carriage(bus, CarriageConfig(), clock=clk, sleep=clk.sleep), p)
    assert ax.x0_m == -0.35 and ax.sign == -1


def test_a_slipped_belt_is_re_driven_to_the_planned_position_and_verified():
    """Fault: the belt slipped 25 mm (less than the driver's own 30 mm wrap guard; a bigger jump faults the driver itself) while the twin did not know. The check logs RAIL_FRAME_MISMATCH, re-drives the carriage to the planned position, verifies, then makes the hop."""
    w, mo, bus, car = rig()
    log = []
    mo.log = log.append
    bus.x_mm += 25.0
    mo.rail_to(mo.kin.pan0 + np.array([0.0, 0.3]))
    assert any("RAIL_FRAME_MISMATCH" in m for m in log) and any("RAIL_CORRECTION 1/2" in m for m in log) and any("RAIL_CORRECTION 1: verified" in m for m in log), log
    assert abs(bus.x_mm - 1100.0) < 1.5                              # the belt really is at the target (planner x 0.3 m, home offset -0.8 m)
    assert abs(w.rail_x(0) - 0.3) < 0.003
    del w, mo; gc.collect()


def test_a_correction_that_does_not_take_is_refused_after_two_attempts():
    """A reading that stays 100 mm off (a sensor or frame fault) however the carriage is driven (sensor or frame fault): two re-drives, then the move is REFUSED with a clear message; the carriage is not driven toward the target."""
    w, mo, bus, car = rig()
    log = []
    mo.log = log.append

    class Stuck(RailAxis):
        x_m = property(lambda self: self.x0_m + self.sign * self.car.x_mm / 1000.0 + 0.1)
    mo.rail_driver.__class__ = Stuck
    belt0 = bus.x_mm
    with pytest.raises(Fail, match=r"still .* off after 2 correction attempts"):
        mo.rail_to(mo.kin.pan0 + np.array([0.0, 0.3]))
    assert sum("RAIL_CORRECTION" in m and "re-driving" in m for m in log) == 2, log
    assert abs(bus.x_mm - belt0) < 150.0, "it must not have hopped to the 0.3 m target"
    del w, mo; gc.collect()


def test_a_gross_disagreement_is_refused_without_driving():
    w, mo, bus, car = rig()
    mo.rail_driver.x0_m += 0.2                                       # 200 mm: more than a correction may drive
    belt0, n_writes = bus.x_mm, len(bus.writes)
    with pytest.raises(Fail, match="more than the 150 mm"):
        mo.rail_to(mo.kin.pan0 + np.array([0.0, 0.3]))
    assert bus.x_mm == belt0
    del w, mo; gc.collect()
