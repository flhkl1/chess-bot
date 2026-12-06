"""Milestones 1-2 of the rail logic: carriage interface, simulated belt error model, closed-loop move_to against a localiser stub. No MuJoCo, no hardware (the 'real' carriage runs on the simulated bus)."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "robot"))
from carriage_driver import LimitError  # noqa: E402
from rail_carriage import BeltErrorModel, MoveFailed, RealCarriage, SimCarriage, closed_loop_move_to  # noqa: E402
from sim_servo_bus import FakeClock, SimServoBus  # noqa: E402
from table_localizer import GroundTruthLocalizer, LocalizationError  # noqa: E402


def rig(seed=0, sign=+1, x0=400.0, **loc_kw):
    car = SimCarriage(BeltErrorModel(seed=seed), sign=sign, table_x0_mm=x0)
    return car, GroundTruthLocalizer(car.pose_truth, seed=seed + 100, **loc_kw)


def test_error_model_is_not_vacuous_open_loop_misses_by_mm():
    """Open loop (trust the encoder) must miss by more than the 1 mm tolerance, or the closed-loop tests prove nothing."""
    errs = []
    for seed in range(20):
        car, _ = rig(seed)
        car.goto_enc(900.0)
        car.goto_enc(200.0)
        car.goto_enc(1500.0)
        errs.append(car.true_x_mm - car.x_enc_mm)
    assert np.percentile(np.abs(errs), 50) > 1.0 and max(np.abs(errs)) < 12.0, errs


def test_backlash_loses_the_play_on_reversal_and_nothing_when_going_on():
    m = BeltErrorModel(backlash_mm=1.0, scale=0.0, slip_sigma=0.0, skip_per_m=0.0)
    m.reset(100.0)
    up = m.update(200.0)
    down = m.update(100.0)
    assert abs(up - 199.5) < 1e-9 and abs(down - 100.5) < 1e-9


@pytest.mark.parametrize("sign", [+1, -1])
@pytest.mark.parametrize("seed", range(8))
def test_closed_loop_converges_to_1mm_of_TRUTH_across_moves_and_reversals(seed, sign):
    car, loc = rig(seed, sign)
    rng = np.random.default_rng(seed)
    for _ in range(6):
        tgt = car.table_x0_mm + sign * rng.uniform(150, 1800)
        r = closed_loop_move_to(car, loc, tgt)
        assert r.converged and r.tries <= 4
        assert abs(tgt - car.table_x_mm) < 1.0 + 3 * 0.3, (tgt, car.table_x_mm)     # tolerance on the measurement plus 3 sigma of localiser noise


def test_already_there_makes_no_move():
    car, loc = rig(1)
    r = closed_loop_move_to(car, loc, car.table_x_mm)
    assert r.converged and r.tries == 0 and car.bus.t > 0 and not any(e.kind == "goto" for e in car.car.events[-1:])


def test_untrusted_pose_is_never_acted_on():
    car, loc = rig(2, sigma_x_mm=4.0)                               # reported sigma above max_sigma_mm
    x0 = car.bus.x_mm
    with pytest.raises(MoveFailed, match="trusted"):
        closed_loop_move_to(car, loc, car.table_x_mm + 100)
    assert abs(car.bus.x_mm - x0) < 0.5            # only the hold ticks, no move


def test_localizer_dropout_is_retried_once_then_fails():
    car, loc = rig(3)
    loc.fail_next(1)
    assert closed_loop_move_to(car, loc, car.table_x_mm + 50).converged
    loc.fail_next(3)
    with pytest.raises(MoveFailed):
        closed_loop_move_to(car, loc, car.table_x_mm + 50)


def test_outlier_pose_is_bounded_by_max_step_and_recovered():
    car, loc = rig(4)
    tgt = car.table_x_mm + 100
    loc.outlier_next(500.0)                                         # a mis-detected marker, small reported cov: never agrees with a second read
    r = closed_loop_move_to(car, loc, tgt)
    assert r.converged and abs(tgt - car.table_x_mm) < 2.0


def test_stuck_carriage_gives_up_instead_of_pushing_forever():
    car, loc = rig(5)
    car.err.scale, car.err.slip_sigma, car.err.skip_per_m = 0.0, 0.0, 0.0
    car.err.backlash_mm = 0.0
    frozen = car.table_x_mm
    loc.truth = lambda: (frozen, 0.0, 0.0)                         # the platform does not move (snagged), the encoder does
    with pytest.raises(MoveFailed, match="not shrinking|corrections"):
        closed_loop_move_to(car, loc, frozen + 80)


def test_target_outside_travel_is_refused_without_moving():
    car, loc = rig(6)
    with pytest.raises(MoveFailed, match="soft limits"):
        closed_loop_move_to(car, loc, car.table_x0_mm + 5000)
    with pytest.raises(LimitError):
        car.goto_enc(-5.0)


def test_twin_follows_via_on_tick():
    seen = []
    car = SimCarriage(BeltErrorModel(seed=1), on_tick=seen.append)
    car.goto_enc(500.0)
    assert seen and abs(seen[-1] - car.true_x_mm) < 1e-9


def test_real_carriage_needs_user_approval_and_runs_on_a_mock_bus():
    with pytest.raises(PermissionError):
        RealCarriage.open("/dev/null")
    bus = SimServoBus(x0_mm=300.0)
    clk = FakeClock(bus)
    car = RealCarriage(bus, clock=clk, sleep=clk.sleep)
    assert bus.regs["Torque_Limit"] == car.car.cfg.torque_limit            # protection registers written, in wheel mode
    car.home(arm_stowed=True)
    car.goto_enc(700.0)
    assert abs(bus.x_mm - 700.0) < 1.0 and abs(car.x_enc_mm - 700.0) < 0.2
    assert car.car.cfg.counts_per_mm == pytest.approx(4096 / 120.0)       # 60T GT2: 120 mm per turn, 0.029 mm per count


@pytest.mark.parametrize("seed", range(10))
def test_converges_with_the_charuco_sim_noise_1p2mm(seed):
    """The charuco agent's sim platform pose accuracy is 0.3-1.2 mm: the M3/M4 runs use the 1.2 mm worst case. The 1 mm gate is unchanged; truth stays within 2.5 mm (noise included)."""
    car, loc = rig(seed, sigma_x_mm=1.2)
    rng = np.random.default_rng(seed)
    for _ in range(5):
        tgt = car.table_x0_mm + rng.uniform(150, 1800)
        r = closed_loop_move_to(car, loc, tgt)
        assert r.converged and abs(tgt - car.table_x_mm) < 2.5


def test_platform_pose_accepts_the_optional_plat_z_and_prior_arguments():
    car, loc = rig(0)
    p = loc.platform_pose(None, plat_z=0.12, prior=(car.table_x_mm, 0.0, 0.0))
    assert abs(p.x_mm - car.table_x_mm) < 3.0


def test_loop_rail_axis_is_a_railaxis_drop_in_and_the_twin_follows_the_true_position():
    from rail_carriage import LoopRailAxis
    car, loc = rig(3, sigma_x_mm=1.2)
    ax = LoopRailAxis(car, loc, origin_mm=1000.0)
    seen = []
    x0 = ax.refresh()
    got = ax.goto(x0 + 0.35, on_tick=seen.append)
    assert abs(got - (x0 + 0.35)) < 0.003 and abs((car.table_x_mm - 1000.0) / 1000.0 - (x0 + 0.35)) < 0.004
    assert seen and abs(seen[-1] - (car.table_x_mm - 1000.0) / 1000.0) < 1e-9 and ax.moves[-1].converged
    assert car.on_tick is None                                     # restored
