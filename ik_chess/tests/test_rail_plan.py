"""Rail-aware stop choice (#220), pure logic: the shortest slide that reaches, computed from a reach callback (no MuJoCo)."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.rail_plan import NoStop, RailStopChooser  # noqa: E402


def chooser(reach, st=0.0, lo=-0.5, hi=0.5, **kw):
    return RailStopChooser(reach, lambda: st, lo, hi, **kw)


XY = (0.1, 0.2)


def test_the_carriage_stays_when_it_already_reaches():
    c = chooser(lambda xy, n, x: True)
    assert c.stop_for(XY, "P", current_m=0.12) == 0.12


def test_the_station_is_next_then_the_shortest_slide():
    c = chooser(lambda xy, n, x: x >= 0.095, step_m=0.015)     # reaches only from x >= 0.095 (a square on the +x side)
    x = c.stop_for(XY, "P", current_m=-0.3)
    assert x == pytest.approx(0.105)                            # 7 steps of 15 mm = 0.105: the first multiple above 0.095 (the -x side never reaches)
    assert c.log[-1][2] == pytest.approx(105.0)


def test_the_nearer_of_the_two_sides_wins():
    c = chooser(lambda xy, n, x: abs(x - 0.0) >= 0.06 and abs(x) <= 0.2, step_m=0.015)
    assert abs(c.stop_for(XY, "P", current_m=0.0)) == pytest.approx(0.06)


def test_never_beyond_the_end_stops():
    c = chooser(lambda xy, n, x: x > 0.45, lo=-0.5, hi=0.4)       # would reach, but only past the travel
    with pytest.raises(NoStop, match="no legal carriage stop"):
        c.stop_for(XY, "P", current_m=0.0)


def test_slide_is_limited_by_max_slide():
    c = chooser(lambda xy, n, x: x > 0.3, max_slide_m=0.2)
    with pytest.raises(NoStop):
        c.stop_for(XY, "P", current_m=0.0)


def test_a_banned_stop_is_not_offered_again():
    c = chooser(lambda xy, n, x: x >= 0.05, step_m=0.025)
    x1 = c.stop_for(XY, "P", current_m=0.0)
    c.ban(XY, x1)
    assert c.stop_for(XY, "P", current_m=0.0) > x1


# ---- the REAL travel bounds every slide target (rail_stops.Limits through Skills.set_travel) ------------------------------------------------------------------------------------------
from ik_chess.motion import Fail, Skills  # noqa: E402
from ik_chess.rail_stops import Limits  # noqa: E402


class _Stub:
    """Just enough of Skills for the travel logic: the layout's own range is wider than the real one (the layout here says +-2 m)."""
    rail_travel, legal_stop, set_travel, _rail_hop = Skills.rail_travel, Skills.legal_stop, Skills.set_travel, Skills._rail_hop
    travel_override = None

    def __init__(self):
        self.rb = {"rail": {"lo": -2.0, "hi": 2.0}}


def test_set_travel_intersects_with_the_layouts_range_and_legal_stop_clamps():
    s = _Stub()
    s.set_travel(Limits.table(), table_x_at_rail0_mm=1219.2)        # rail 0 = the table's middle
    lo, hi = s.rail_travel()
    assert lo == pytest.approx((Limits.table().lo_mm - 1219.2) / 1000) and hi == pytest.approx((Limits.table().hi_mm - 1219.2) / 1000)
    assert s.legal_stop(-1.9) == lo and s.legal_stop(1.9) == hi and s.legal_stop(0.0) == 0.0


def test_a_slide_that_would_pass_the_end_stop_is_never_offered_nor_driven():
    s = _Stub()
    s.set_travel(Limits.table(), table_x_at_rail0_mm=1219.2)
    lo, hi = s.rail_travel()
    c = RailStopChooser(lambda xy, n, x: x > hi - 0.02 or x < -9, lambda: hi - 0.1, lo, hi)      # the square is only reachable beyond the stop (x > hi - 10 mm is within; x just past hi would be offered by an unbounded search)
    got = c.stop_for(XY, "P", current_m=0.0)
    assert lo <= got <= hi
    c2 = RailStopChooser(lambda xy, n, x: x > hi + 0.001, lambda: hi - 0.1, lo, hi)             # reachable ONLY past the end stop
    with pytest.raises(NoStop):
        c2.stop_for(XY, "P", current_m=0.0)
    with pytest.raises(Fail, match="beyond the legal travel"):
        s._rail_hop(hi + 0.05)                                                                  # the last guard: even a direct hop is refused


def test_rail_travel_does_not_shadow_the_transport_planner():
    """Skills.travel is the arm's transport planner (called with held=, rel=, label=): the rail's travel limits must live under another name (a clash made every move raise TypeError in the first M4 run)."""
    import inspect
    assert {"held", "rel", "label", "q_goal"} <= set(inspect.signature(Skills.travel).parameters)
    assert hasattr(Skills, "rail_travel")
