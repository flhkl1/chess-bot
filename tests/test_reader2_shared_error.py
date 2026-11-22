import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "pieces" / "reader2"))
from shared_error import by, shared_error


def test_independent_errors_give_small_f_and_rho():
    rng = np.random.default_rng(0)
    n = 200000
    y = rng.integers(0, 13, n)
    a = np.where(rng.random(n) < 0.05, (y + 1 + rng.integers(0, 12, n)) % 13, y)
    b = np.where(rng.random(n) < 0.05, (y + 1 + rng.integers(0, 12, n)) % 13, y)
    r = shared_error(y, a, b)
    assert r["f_any"] == np.mean((a != y) & (b != y))
    assert r["f"] < r["f_any"] and r["rho"] < 0.02  # same wrong class by chance is ~1/12 of joint errors


def test_perfectly_shared_errors_have_rho_one_and_cannot_certify():
    y = np.zeros(1000, int)
    a = b = np.where(np.arange(1000) % 10 == 0, 5, 0)
    r = shared_error(y, a, b)
    assert r["rho"] == 1.0 and r["f"] == 0.1 and r["cert64_best_board_conf"] < 0.01


def test_zero_shared_errors_bound_is_rule_of_three():
    y = np.zeros(23100, int)
    r = shared_error(y, y, y)
    assert abs(r["f_cp95_upper"] - 3.69 / 23100) < 5e-5  # two-sided CP 95% ~ 3.69/n
    assert r["cert64_best_board_conf"] > 0.98


def test_by_splits():
    y = np.array([0, 0, 1, 1]); a = np.array([0, 2, 1, 1]); b = np.array([0, 2, 1, 3])
    r = by(y, a, b, key=y)
    assert set(r) == {"0", "1"} and r["0"]["n_shared"] == 1 and r["1"]["n_shared"] == 0


def test_capture_format_roundtrip():
    from capture_format import fen_to_labels, pairs, validate

    fen = "8/8/3Q4/8/8/8/8/4k3"
    y = fen_to_labels(fen)
    assert y[5 * 8 + 3] == 5 and y[4] == 12 and sum(v > 0 for v in y) == 2
    R, t = np.eye(3).tolist(), [0, 0, 1]
    mk = lambda cam, **kw: {"camera": cam, "image": "x.jpg", "calib_version": "c", "pose": {"R": R, "t": t}, **kw}  # noqa: E731
    d = {"format": "chess-bot paired capture v1", "board_id": "b1", "session": "s1", "fen": fen, "labels": y, "label_source": "human",
         "views": [mk("overhead"), mk("wrist", wrist={"elevation_deg": 50, "range_cm": 8})]}
    validate(d)
    Y, A, B, G, E, _ = pairs([d], {("b1", 0): y, ("b1", 1): y})
    assert len(Y) == 64 and set(E) == {"45-60"} and shared_error(Y, A, B, G)["f"] == 0
    d["labels"] = [0] * 64
    import pytest
    with pytest.raises(ValueError):
        validate(d)
