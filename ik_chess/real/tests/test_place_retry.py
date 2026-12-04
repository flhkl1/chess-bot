"""#322: a plan whose piece ends more than PLACE_TOL_MM from the square centre (measured on the twin after the release) is re-planned with another put-down heading, deterministically, and the best plan is kept.

No simulator: a stub twin whose `_plan_move_impl` returns the error that each excluded-heading set produces (e7e5 on the former +50/+50 arm with the camera box: 5.2 mm at the 120 deg heading, 0.7 mm at 240 deg)."""
from types import SimpleNamespace

import numpy as np
import pytest

from real import twin as T


class _Tw:
    def __init__(self, errs_by_yaw, first_yaw):
        self.errs, self.mo = errs_by_yaw, SimpleNamespace(place_log=[], avoid_place_yaws=())
        self.player = SimpleNamespace(checkpoint=lambda: ("ck", len(self.calls)), restore=self._restore)
        self.calls, self.restored, self.yaw = [], None, first_yaw
        self.mo.place_log.append(dict(yaw_deg=first_yaw))

    def _restore(self, ck):
        self.restored = ck

    def _plan_move_impl(self, board, mv, q_start, offsets, clock):
        self.calls.append(tuple(self.mo.avoid_place_yaws))
        order = [120.0, 130.0, 240.0, 250.0]                       # the planner's ranking, best first; excluded headings are skipped
        yaw = next((y for y in order if not any(abs(np.deg2rad(y) - a) < 1e-6 for a in self.mo.avoid_place_yaws)), None)
        if yaw is None:
            return SimpleNamespace(ok=False, result=None, clearance={})                  # no heading left: the planner refuses
        self.mo.place_log.append(dict(yaw_deg=yaw))
        return SimpleNamespace(ok=True, result=SimpleNamespace(err_mm=self.errs[yaw], kind="normal"), clearance={})


def _plan(err, ok=True, kind="normal"):
    return SimpleNamespace(ok=ok, result=SimpleNamespace(err_mm=err, kind=kind), clearance={})


def test_a_plan_within_the_tolerance_is_returned_untouched():
    tw = _Tw({120.0: 0.5}, 120.0)
    p = _plan(2.9)
    assert T._retry_for_placement(tw, p, None, None, None, None, True) is p and tw.calls == []


def test_a_plan_beyond_the_tolerance_is_replanned_with_the_next_heading_and_the_best_is_kept():
    tw = _Tw({120.0: 5.2, 130.0: 4.4, 240.0: 0.7, 250.0: 1.0}, 120.0)
    out = T._retry_for_placement(tw, _plan(5.2), None, None, None, None, True)
    assert out.result.err_mm == 0.7 and [round(np.degrees(a)) for a in tw.calls[-1]] == [120, 130], tw.calls
    assert len(tw.calls) == 2 and tw.mo.avoid_place_yaws == (), "the retry stops at the first plan within the tolerance and clears the exclusions"
    assert tw.restored == ("ck", 2) or tw.restored is not None
    assert out.clearance["placement_tries"][0]["err_mm"] == 5.2 and out.clearance["placement_tries"][-1]["err_mm"] == 0.7


def test_when_no_heading_gets_within_the_tolerance_the_smallest_error_wins_after_at_most_four_tries():
    tw = _Tw({120.0: 5.2, 130.0: 4.4, 240.0: 3.6, 250.0: 3.9}, 120.0)
    tw.errs[120.0] = 5.2
    out = T._retry_for_placement(tw, _plan(5.2), None, None, None, None, True)
    assert out.result.err_mm == 3.6 and len(tw.calls) <= T.PLACE_TRIES


def test_castles_and_failed_plans_are_not_retried():
    tw = _Tw({120.0: 5.2}, 120.0)
    c, f = _plan(5.2, kind="castle"), _plan(5.2, ok=False)
    assert T._retry_for_placement(tw, c, None, None, None, None, True) is c
    assert T._retry_for_placement(tw, f, None, None, None, None, True) is f and tw.calls == []


def test_a_planner_built_without_the_twin_has_no_excluded_put_down_headings():
    """The retry sets `avoid_place_yaws` on the twin's Skills only, but _plan_place_yaws reads it on every Skills: without a class default the rail planner tests died with an AttributeError on the first put-down."""
    from ik_chess import motion as M
    assert M.Skills.avoid_place_yaws == ()
