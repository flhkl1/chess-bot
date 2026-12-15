"""#406 / #400: the long arm's near gap (pan axis to the near edge of the squares) is never below 80 mm. At 75 mm (what the old `border + 0.050` rule allowed at a 25 mm border) the planned first pick of a far
square passes 7.5 mm from the board slab and the executed move trips the tracking guard (jobs 8989, 8991, 9006, 10298); 80-100 mm pass. A request below 80 mm is raised to 80 mm and says so (UserWarning). The stock arm is unchanged.
Layout only: no world is built (fast tier)."""
import sys
import warnings
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for  # noqa: E402

SQ = 0.057
LONG = "ext:140,150"


def gap_of(L):
    return L.center[1] - 0.0388 - 4 * L.square


def test_long_arm_75_mm_is_raised_to_80_mm_and_says_so():
    with pytest.warns(UserWarning, match="80 mm minimum"):
        L = layout_for(SQ, LONG, near_gap=0.075, border=0.025)
    assert abs(gap_of(L) - 0.080) < 1e-9


@pytest.mark.parametrize("gap", [0.080, 0.090, 0.100])
def test_long_arm_gaps_from_80_mm_are_kept_without_a_warning(gap):
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        L = layout_for(SQ, LONG, near_gap=gap, border=0.025)
    assert abs(gap_of(L) - gap) < 1e-9


def test_long_arm_default_gap_is_unchanged():
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        L = layout_for(SQ, LONG, border=0.025)
    assert abs(gap_of(L) - 0.100) < 1e-9


def test_stock_arm_is_unchanged():
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        L = layout_for(0.03, "stock", near_gap=0.065, border=0.015)
    assert abs(gap_of(L) - 0.065) < 1e-9


def test_minimum_constant_is_80_mm():
    from ik_chess.geometry import LONG_ARM_MIN_NEAR_GAP
    assert LONG_ARM_MIN_NEAR_GAP == 0.080
