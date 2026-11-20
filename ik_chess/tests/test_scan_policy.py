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
    p = ScanPolicy(recentre_knights=True)         # knights are off by default; with them on, their confidence floor is lower
    est = {"a2": e(5, conf=0.3), "b1": e(5, conf=0.3, letter="N"), "c1": e(5, conf=0.2, letter="N")}
    assert [sq for sq, _ in p.select(est)] == ["b1"]


def test_most_displaced_first_and_capped():
    est = {f"a{i}": e(4 + i) for i in range(1, 8)}
    assert [sq for sq, _ in ScanPolicy(max_n=3).select(est)] == ["a7", "a6", "a5"]


def test_mark_not_found_makes_every_square_finite_or_explicit():
    import numpy as np
    from ik_chess.boardscan import BoardScan
    nan = float("nan")
    est = {"e2": dict(dx_mm=1.0, dy_mm=0.0, magnitude_mm=1.0, sigma_mm=0.5, conf=0.9, off_centre=False),
           "d2": dict(dx_mm=5.0, dy_mm=0.0, magnitude_mm=5.0, sigma_mm=0.5, conf=nan, off_centre=False),
           "c2": dict(dx_mm=nan, dy_mm=nan, magnitude_mm=nan, sigma_mm=nan, conf=0.9, off_centre=True), "_meta": {}}
    out = BoardScan.mark_not_found(est)
    assert out["e2"]["found"] and not out["d2"]["found"] and not out["c2"]["found"]
    assert out["_meta"]["not_found"] == ["d2", "c2"]
    assert not out["c2"]["off_centre"] and out["c2"]["conf"] == 0.0 and np.isinf(out["c2"]["sigma_mm"])
    assert ScanPolicy().select(out) == []              # a not-found square is never re-centred


def test_knights_never_selected_on_scan_alone_and_exclude():
    est = {"g1": e(10, conf=0.9, letter="N"), "a2": e(5), "b2": e(6)}
    assert [sq for sq, _ in ScanPolicy().select(est)] == ["b2", "a2"]
    assert [sq for sq, _ in ScanPolicy(recentre_knights=True).select(est)][0] == "g1"
    assert [sq for sq, _ in ScanPolicy().select(est, exclude={"b2"})] == ["a2"]      # already tried this check: never again
    est["a2"]["found"] = False
    assert ScanPolicy().select(est, exclude={"b2"}) == []


def test_hover_confirm_gate():
    p = ScanPolicy(confirm_mm=2.0)
    assert p.hover_confirms(3.1, 0.6)
    assert not p.hover_confirms(1.4, 0.6)            # the wrist look measures the piece within the target: a false trigger of the scan, do not grasp
    assert not p.hover_confirms(5.0, 0.05)           # an unusable look confirms nothing
    assert ScanPolicy(confirm_mm=None).hover_confirms(0.0, 0.0)
