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
