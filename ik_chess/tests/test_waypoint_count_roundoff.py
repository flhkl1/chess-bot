"""#409/#387: the waypoint count of a checked path was ceil(L / STEP) + 1, and a flat leg of exactly 10 or 15 steps (0.08 m, 0.12 m at 8 mm) has L / STEP = 10.0 or 10.000000000000002 depending on
the last bits, so the count flipped by one, the waypoints and the yaw/tilt interpolation re-spaced (1.4e-3 rad) and the path changed at sub-mm scale between renderers/runs (21 of 396 arcs).
The count must not change when the endpoints move by round-off (1e-12)."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import motion as M  # noqa: E402

EPS = (-3e-12, -1e-12, 0.0, 1e-12, 2e-12, 3e-12)
LEGS = (0.04, 0.08, 0.12, 0.16)


@pytest.mark.parametrize("leg", LEGS)
def test_line_count_is_stable_under_roundoff(leg):
    mo = object.__new__(M.Motion)
    p0 = np.array([0.1, 0.1, 0.05])
    counts = {len(mo.line(p0, p0 + np.array([leg + e, 0.0, 0.0]))) for e in EPS}
    assert len(counts) == 1, f"leg {leg} m: waypoint counts {sorted(counts)}"


@pytest.mark.parametrize("leg", LEGS)
def test_slanted_and_arc_counts_are_stable_under_roundoff(leg):
    p0 = np.array([0.1, 0.1, 0.05])
    for fn, arg in ((M.bezier_slanted, 0.0), (M.bezier_arc, 0.05)):
        counts = {len(fn(p0, p0 + np.array([leg + e, 0.0, 0.0]), arg)) for e in EPS}
        assert len(counts) == 1, f"{fn.__name__} leg {leg} m: waypoint counts {sorted(counts)}"
