"""The widened joint band that contains the parking pose (rests ON the wrist's hard stop) is for the parking start and end only."""
import numpy as np

from ik_chess.arm import band_violation

SLO, SHI = np.full(5, -1.66), np.full(5, 1.66)


def col(v):
    return np.asarray(v, float)[:, None]


def test_start_in_band_moving_inward_is_allowed():
    assert band_violation(col(np.linspace(-1.84, -0.5, 100)), SLO, SHI) == 0.0


def test_end_in_band_moving_outward_is_allowed():
    assert band_violation(col(np.linspace(-0.5, -1.84, 100)), SLO, SHI) == 0.0


def test_mid_move_excursion_into_the_band_is_refused():
    x = np.concatenate([np.linspace(0, -1.8, 50), np.linspace(-1.8, 0.2, 50)])      # starts inside, dips into the band mid-move, leaves again
    assert band_violation(col(x), SLO, SHI) > 0.1


def test_start_in_band_then_re_entering_it_mid_move_is_refused():
    x = np.concatenate([np.linspace(-1.84, -0.5, 40), np.linspace(-0.5, -1.8, 20), np.linspace(-1.8, 0.0, 40)])
    assert band_violation(col(x), SLO, SHI) > 0.1


def test_whole_move_inside_the_range_is_fine():
    assert band_violation(col(np.linspace(-1.6, 1.6, 100)), SLO, SHI) == 0.0
