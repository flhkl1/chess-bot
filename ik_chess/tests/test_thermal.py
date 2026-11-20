"""Servo thermal model and rest-break governor (thermal.py, #111/#91). Pure numpy. Run from ik_chess/: python -m pytest tests/test_thermal.py -q"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import thermal as th  # noqa: E402

P = th.ThermalParams()


def test_exact_step_is_consistent_and_converges_to_the_steady_state():
    T0 = np.array([25.0, 25.0])
    pw = P.power(np.array([1.0, 0.2]))
    a = th.step(th.step(T0, pw, 100.0, P), pw, 100.0, P)
    b = th.step(T0, pw, 200.0, P)
    assert np.allclose(a, b)
    assert np.allclose(th.step(T0, pw, 50 * P.tau_th, P), P.t_amb + P.r_th * pw, atol=1e-6)


def test_heating_goes_with_torque_squared():
    i = lambda tau: P.i_noload + P.i_stall * tau / P.tau_stall
    assert np.isclose(P.power(2.0) / P.power(1.0), (i(2.0) / i(1.0)) ** 2)


def test_light_duty_needs_no_break_and_a_heavy_load_gets_one():
    dt = 0.02
    light = np.full((int(60 / dt), 5), 0.15 * P.tau_stall)             # a minute at 15 % of stall on every joint
    g = th.Governor(P)
    assert g.rest_before(light, dt) == 0.0
    heavy = np.full((int(40 / dt), 5), 0.6 * P.tau_stall)
    g2 = th.Governor(P)
    for _ in range(30):                                                 # 40 s of heavy load, repeated: the governor must hold the temperature under the limit
        g2.rest_before(heavy, dt)
        g2.record(heavy, dt)
        assert g2.T.max() <= P.t_limit + 1e-3, g2.T.max()
    assert g2.infeasible == 0
    assert g2.breaks, "a sustained 60 % load must trigger rest breaks"
    assert g2.peak.max() <= P.t_limit + 0.5


def test_rest_time_cools_to_the_target():
    T = np.array([55.0, 30.0, 25.0, 25.0, 25.0])
    s = th.rest_time(T, P)
    T2 = th.step(T, P.power(np.full(5, 0.1 * P.tau_stall)), s, P)
    assert T2.max() <= P.t_limit - 5.0 + 1e-6
