"""ScanPolicy (issue #112): schedule and the sigma-aware 3 mm decision. Pure logic, no MuJoCo."""
from ik_chess.boardscan import ScanPolicy


def e(mag, sig=1.0, conf=0.9, letter="P"):
    return dict(magnitude_mm=mag, sigma_mm=sig, conf=conf, letter=letter)


def test_schedule_periodic_and_events():
    p = ScanPolicy(every_n_plies=6)
    assert p.due(0, None) is None
    assert [k for k in range(1, 20) if p.due(k, "normal")] == [6, 12, 18]
    assert p.due(3, "capture") == "after_capture"
    assert p.due(3, "castle") == "after_castle"
    assert ScanPolicy(after_capture=False, after_castle=False).due(3, "capture") is None
    assert ScanPolicy(every_n_plies=0).due(6, "normal") is None


def test_threshold_and_sigma():
    p = ScanPolicy()
    est = {"e2": e(2.9), "d2": e(3.1, sig=0.5), "c2": e(3.5, sig=2.0), "b2": e(6.0, sig=2.0), "_meta": {}}
    assert [sq for sq, _ in p.select(est)] == ["b2", "d2"]       # c2: 3.5 mm < 2 sigma = 4 mm -> inside the noise; e2 under the threshold
    assert [sq for sq, _ in ScanPolicy(thresh_mm=2.0).select({"e2": e(2.9)})] == ["e2"]      # the threshold is a parameter


def test_confidence_floors():
    p = ScanPolicy()
    est = {"a2": e(5, conf=0.3), "b1": e(5, conf=0.3, letter="N"), "c1": e(5, conf=0.2, letter="N")}
    assert [sq for sq, _ in p.select(est)] == ["b1"]


def test_most_displaced_first_and_capped():
    est = {f"a{i}": e(4 + i) for i in range(1, 8)}
    assert [sq for sq, _ in ScanPolicy(max_n=3).select(est)] == ["a7", "a6", "a5"]
