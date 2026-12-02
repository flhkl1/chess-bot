"""#373: the shared put-down re-plan (ik_chess.placement.replan_for_placement) on stubs, no simulator."""
import numpy as np

from ik_chess.placement import PLACE_TOL_MM, PLACE_TRIES, replan_for_placement


def _run(errs, first_yaw=120.0):
    order = [120.0, 130.0, 240.0, 250.0]
    st = dict(avoid=(), yaw=first_yaw, calls=[], restored=None)

    def run():
        y = next((y for y in order if not any(abs(np.deg2rad(y) - a) < 1e-6 for a in st["avoid"])), None)
        st["calls"].append(st["avoid"])
        st["yaw"] = y
        return dict(ok=y is not None, err=float("nan") if y is None else errs[y])
    first = dict(ok=True, err=errs[first_yaw])
    out = replan_for_placement(first, run, lambda r: r["err"], lambda r: r["ok"], lambda: st["yaw"], lambda a: st.update(avoid=a), lambda: ("ck", len(st["calls"])), lambda c: st.update(restored=c))
    return out, st


def test_within_tolerance_nothing_happens():
    out, st = _run({120.0: 2.9})
    assert out[1] is None and st["calls"] == []


def test_next_heading_wins_and_the_exclusions_are_cleared():
    (best, tried), st = _run({120.0: 5.2, 130.0: 4.4, 240.0: 0.7, 250.0: 1.0})
    assert best["err"] == 0.7 and len(st["calls"]) == 2 and st["avoid"] == () and tried[0]["err_mm"] == 5.2 and st["restored"] == ("ck", 2)


def test_smallest_error_after_at_most_four_tries_when_none_is_within():
    (best, tried), st = _run({120.0: 5.2, 130.0: 4.4, 240.0: 3.6, 250.0: 3.9})
    assert best["err"] == 3.6 and len(st["calls"]) <= PLACE_TRIES and PLACE_TOL_MM == 3.0
