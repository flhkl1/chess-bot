import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src" / "pieces" / "reader2"))
import calibrate as C

BINS = [(0, 45), (45, 60), (60, 75), (75, 91)]


def _boards(n_per_bin, over, rng, bins=(0, 1, 2)):
    """synthetic boards: calibrated logits z (labels drawn from softmax(z)), reported logits inflated by `over[bin]` in steep bins."""
    out = []
    for k in bins:
        for _ in range(n_per_bin):
            z = rng.normal(0, 2.0, (64, 13))
            p = C.softmax(z)
            y = (p.cumsum(-1) > rng.random((64, 1))).argmax(-1)
            out.append({"el": float(np.mean(BINS[k])), "L": z * over[k], "y": y})
    return out


def test_elevation_bin_edges():
    assert [C.elevation_bin(e) for e in (0, 44.9, 45, 59.9, 60, 74.9, 75, 90)] == [0, 0, 1, 1, 2, 2, 3, 3]


def test_fit_gives_per_bin_temperature_and_marks_empty_bins_uncalibrated():
    rng = np.random.default_rng(0)
    boards = _boards(6, over=[1.0, 1.5, 3.0, 1.0], rng=rng)
    p = C.fit_elevation_temperatures(boards, T0=1.0, bias=np.zeros(13))
    assert 0.8 < p["tau"]["0"] < 1.3 and 1.2 < p["tau"]["1"] < 1.9 and 2.3 < p["tau"]["2"] < 3.8
    assert p["tau"]["3"] is None and p["fit_boards"]["3"] == 0  # no fit board at >= 75 degrees: no trusted temperature
    assert "first estimate" in p["note"]


def test_apply_view_aware_flags_uncalibrated_bin_and_uses_global_T_there():
    rng = np.random.default_rng(1)
    p = C.fit_elevation_temperatures(_boards(6, [1.0, 1.5, 3.0, 1.0], rng), T0=1.3, bias=np.zeros(13))
    L = rng.normal(0, 3.0, (64, 13))
    P, info = C.apply_view_aware(L, 80.0, p, T0=1.3, bias=np.zeros(13))
    assert info == {"bin": 3, "trusted": False, "reason": "uncalibrated: probe"}
    assert np.allclose(P, C.softmax(L / 1.3))
    P2, info2 = C.apply_view_aware(L, 65.0, p, T0=1.3, bias=np.zeros(13))
    assert info2["trusted"] and not np.allclose(P2, P)


def test_no_elevation_is_bit_identical_to_the_global_calibration():
    rng = np.random.default_rng(2)
    L = rng.normal(0, 3.0, (64, 13))
    b = rng.normal(0, 0.3, 13)
    P, info = C.apply_view_aware(L, None, {"tau": {}}, T0=1.1, bias=b)
    assert np.array_equal(P, C.apply(L, 1.1, b)) and info["trusted"] is True and info["bin"] is None


def test_view_aware_calibration_cuts_confident_errors_in_the_overconfident_bin():
    rng = np.random.default_rng(3)
    fit = _boards(8, [1.0, 1.0, 3.0, 1.0], rng, bins=(0, 1, 2))
    held = _boards(10, [1.0, 1.0, 3.0, 1.0], rng, bins=(2,))
    p = C.fit_elevation_temperatures(fit, T0=1.0, bias=np.zeros(13))
    def confident_wrong(use_bins):
        n = 0
        for b in held:
            P = C.apply_view_aware(b["L"], b["el"], p, T0=1.0, bias=np.zeros(13))[0] if use_bins else C.apply(b["L"], 1.0, np.zeros(13))
            n += int(((P.argmax(-1) != b["y"]) & (P.max(-1) >= 0.97)).sum())
        return n
    assert confident_wrong(True) < 0.5 * confident_wrong(False)


def test_committed_temperatures_are_labelled_first_estimate():
    j = json.load(open(ROOT / "results" / "pieces" / "reader2" / "elevation_temperatures.json"))
    assert "first estimate" in j["note"] and j["tau"]["3"] is None and j["fit_boards"] == {"0": 5, "1": 6, "2": 6, "3": 0}
