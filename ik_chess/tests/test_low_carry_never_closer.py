"""#299: a LOW carry arc (corridor ladder, slide) is taken only when it keeps the clearance of the normal carry of the same move. No simulator: the selection rule on a stub.
Regressions from the scorecard (tour_k, seed 1, stock arm, team27): Nb5 carried 4.97 mm from b_P_7 where the normal carry kept 7.66 mm; c6 carried 1.62 mm from w_N_1 where the normal carry kept 2.78 mm."""
import numpy as np

from ik_chess import motion as M


class Stub(M.Motion):
    def __init__(self):
        self.msgs = []
        self.log = self.msgs.append


def arcs(*cls_mm):
    return [(c / 1000.0, np.full((2, 6), float(i)), "arc", 0.03 + i) for i, c in enumerate(cls_mm)]


NORMAL = np.zeros((1, 6)) - 1


def test_nb5_a_low_arc_under_the_normal_carry_clearance_is_refused():
    assert Stub()._low_or(arcs(4.97), 0.00766, NORMAL, "carry") is NORMAL


def test_c6_a_tight_low_arc_is_refused_even_when_the_normal_carry_is_tight_too():
    assert Stub()._low_or(arcs(1.62), 0.00278, NORMAL, "carry") is NORMAL
    got = Stub()._low_or(arcs(2.0, 2.78), 0.00278, NORMAL, "carry")
    assert float(got[0, 0]) == 1.0, "against a tight normal carry (stock board, 2.5 mm everywhere) a low arc that keeps as much is taken"


def test_a_low_arc_that_keeps_the_normal_clearance_and_5_mm_is_taken_in_ladder_order():
    got = Stub()._low_or(arcs(4.0, 8.0, 9.0), 0.00766, NORMAL, "carry")
    assert float(got[0, 0]) == 1.0


def test_no_old_path_at_all_still_allows_a_low_arc_with_5_mm():
    assert Stub()._low_or(arcs(6.0), 0.0, None, "carry") is not None
    assert Stub()._low_or(arcs(3.0), 0.0, None, "carry") is None


def test_a_tie_to_float_noise_keeps_the_low_arc():
    """e2-e4 on the long arm: both carries limited by the same pose, 30.87 mm against 30.87 mm differing in the 6th digit; the low arc must not be refused on that."""
    got = Stub()._low_or(arcs(30.870004), 0.030870009, NORMAL, "carry")
    assert float(got[0, 0]) == 0.0


def test_a_real_loss_of_0_05_mm_is_not_a_tie():
    assert Stub()._low_or(arcs(7.61), 0.00766, NORMAL, "carry") is NORMAL
    assert Stub()._low_or(arcs(7.65), 0.00766, NORMAL, "carry") is NORMAL
