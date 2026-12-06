"""#299 (#109): the low carry is ON by default with a PER-MOVE fallback: `_carry_choice` plans the whole carry both ways and keeps the low one only when its clearance (housing counted) is at
least the normal carry's; otherwise that move is planned with the normal carry. No simulator: the decision rule on a stub, with fixed clearances. No threshold is touched."""
from types import SimpleNamespace

import pytest

from ik_chess import motion as M


class Stub(M.Motion):
    def __init__(self, clear_low, clear_normal, path_clear=True, low_plans=True):
        self.msgs = []
        self.log = self.msgs.append
        self.held, self.rel = "w_N_1", None
        self.cl = SimpleNamespace(housing_veto=0.0)
        self._cl = {"low": clear_low, "normal": clear_normal}
        self._path_clear, self._low_plans = path_clear, low_plans

    def _corridor_on(self):
        return True

    def _low_path_clear(self, target_xy):
        return self._path_clear

    def _carry_plan(self, target_xy):
        kind = "low" if M.CARRY_CORRIDOR else "normal"
        if kind == "low" and not self._low_plans:
            raise M.Fail("carry", "no low plan")
        return (None, None, None, [kind], [kind], [kind])

    def check_leaving(self, qs, held, rel):
        return self._cl[qs[0]]


@pytest.fixture(autouse=True)
def corridor_on(monkeypatch):
    monkeypatch.setattr(M, "CARRY_CORRIDOR", True)


def test_an_open_board_move_keeps_the_low_carry():
    s = Stub(clear_low=0.0309, clear_normal=0.0309)           # e2-e4 on the long arm: both limited by the same pose
    assert s._carry_choice((0, 0))[4] == ["low"] and s.carry_kept_low
    assert s.carry_decisions[-1]["kept"] == "low"
    assert M.CARRY_CORRIDOR is True


def test_a_move_whose_low_carry_would_keep_less_than_the_normal_carry_falls_back_to_the_normal_carry():
    s = Stub(clear_low=0.00154, clear_normal=0.00525)           # stock c6: 1.54 mm low against 5.25 mm normal
    assert s._carry_choice((0, 0))[4] == ["normal"] and not s.carry_kept_low
    assert s.carry_decisions[-1]["kept"] == "normal"
    assert M.CARRY_CORRIDOR is True, "the flag is restored after the per-move fallback"


def test_a_real_loss_of_a_hundredth_of_a_mm_is_refused_but_float_noise_is_a_tie():
    assert Stub(0.00765, 0.00766)._carry_choice((0, 0))[4] == ["normal"]
    assert Stub(0.00766 - 1e-9, 0.00766)._carry_choice((0, 0))[4] == ["low"]


def test_a_risky_move_is_never_tried_low():
    s = Stub(clear_low=1.0, clear_normal=0.001, path_clear=False)
    assert s._carry_choice((0, 0))[4] == ["normal"] and s.carry_decisions[-1]["reason"] == "risky"
    assert M.CARRY_CORRIDOR is True


def test_a_low_carry_that_does_not_plan_falls_back_to_the_normal_carry():
    assert Stub(0.01, 0.01, low_plans=False)._carry_choice((0, 0))[4] == ["normal"]
