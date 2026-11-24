import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "pieces" / "reader2"))
import calibrate as C


def _synth(n=600, over=3.0, seed=0):
    rng = np.random.default_rng(seed)
    z = rng.normal(0, 2.0, (n, 64, 13))  # a CALIBRATED model: labels are drawn from softmax(z)
    p = C.softmax(z)
    y = (p.cumsum(-1) > rng.random((n, 64, 1))).argmax(-1)
    return z * over, y  # reported logits inflated by `over` -> true temperature is `over`


def test_temperature_recovers_overconfidence():
    z, y = _synth()
    T, b = C.fit(z, y, bias=False)
    assert 2.4 < T < 3.6
    P0, P1 = C.softmax(z), C.apply(z, T, b)
    assert C.report(P1, y)["ece"] < C.report(P0, y)["ece"]


def test_bias_fixes_prior_shift():
    z, y = _synth(over=1.0, seed=1)
    z[..., 0] += 1.5  # sampler favoured class 0
    T, b = C.fit(z, y, bias=True)
    assert b[0] - b[1:].mean() < -1.0


def test_gate_counts_and_cp():
    y = np.zeros((10, 64), int)
    P = np.full((10, 64, 13), 1e-5)
    P[..., 0] = 1 - 12e-5
    r = C.report(P, y)
    assert r["gate"]["0.99"]["declared"] == 10 and r["gate"]["0.99"]["failures"] == 0
    assert 0.25 < r["gate"]["0.99"]["fail_cp95_upper"] < 0.35
