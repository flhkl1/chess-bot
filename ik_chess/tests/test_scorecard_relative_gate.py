"""#299: the low carry is judged against the carry-off baseline, ply by ply (not against the absolute 5 mm gate, which counts the clock press in both runs).
No simulator. Run from ik_chess/: python -m pytest tests/test_scorecard_relative_gate.py -q"""
import copy
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import scorecard as S

V0 = dict(collision=0, neighbour_clearance=0)


def row(ply, outcome="clean", viol=None, **clr):
    c = dict(piece=8.0, board=20.0, clock=6.0, other=30.0, floor=30.0)
    c.update(clr)
    return dict(ply=ply, san=f"m{ply}", outcome=outcome, violations=dict(V0, **(viol or {})), min_clear_mm=c, min_where={"piece": dict(kind="carry", arm="a", piece="p")})


def test_identical_runs_pass():
    off = [row(1), row(2)]
    assert S.compare_to_baseline(copy.deepcopy(off), off) == ([], [])


def test_a_lower_minimum_clearance_with_the_carry_on_is_a_regression_even_above_5_mm():
    bad, _ = S.compare_to_baseline([row(1, piece=7.0)], [row(1, piece=8.0)])
    assert len(bad) == 1 and "piece 7.0 mm against the baseline's 8.0" in bad[0] and "carry" in bad[0]


def test_stock_c6_style_case_is_caught():
    """Carry 1.62 mm to the knight where the baseline carry kept 8 mm, and the pawn is lost at release."""
    bad, _ = S.compare_to_baseline([row(4, outcome="fail_paused_7.4", viol=dict(neighbour_clearance=1), piece=1.62)], [row(4, piece=8.0)])
    assert any("fails" in b for b in bad) and any("neighbour_clearance" in b for b in bad) and any("1.62" in b for b in bad)


def test_a_violation_the_baseline_also_has_is_not_a_regression_but_a_new_one_is():
    both = S.compare_to_baseline([row(1, viol=dict(neighbour_clearance=1), clock=3.41)], [row(1, viol=dict(neighbour_clearance=1), clock=3.41)])
    assert both == ([], [])
    assert S.compare_to_baseline([row(1, viol=dict(collision=1))], [row(1)])[0]


def test_higher_clearance_and_unreached_plies():
    bad, skipped = S.compare_to_baseline([row(1, piece=9.0), row(2)], [row(1, piece=8.0)])
    assert bad == [] and len(skipped) == 1 and "ply 2" in skipped[0]


def _tie(r, low=7.81, normal=7.81):
    r = copy.deepcopy(r)
    r["carry_plan"] = [dict(low_mm=low, normal_mm=normal, kept="low")]
    return r


def test_a_planned_tie_is_judged_on_the_plan_and_the_executed_clearance_is_reported():
    """The user's decision (2026-12-01, #299 b): plans that tie are judged on the plan; the executed clearance is reported and must still pass the absolute 5 mm gate."""
    notes = []
    bad, _ = S.compare_to_baseline([_tie(row(3, piece=7.62))], [row(3, piece=7.63)], notes)
    assert bad == [] and len(notes) == 1 and "planned tie" in notes[0] and "7.62" in notes[0]


def test_a_planned_tie_does_not_excuse_an_executed_clearance_under_5_mm():
    bad, _ = S.compare_to_baseline([_tie(row(3, piece=4.9))], [row(3, piece=7.63)], [])
    assert len(bad) == 1 and "4.9" in bad[0]


def test_without_a_planned_tie_any_executed_loss_is_still_a_regression():
    assert S.compare_to_baseline([_tie(row(3, piece=7.62), low=7.6, normal=7.81)], [row(3, piece=7.63)], [])[0]      # the low carry planned WORSE: no tie
    assert S.compare_to_baseline([row(3, piece=7.62)], [row(3, piece=7.63)], [])[0]                                  # no carry decision at all


def test_a_planned_tie_does_not_excuse_a_new_violation():
    bad, _ = S.compare_to_baseline([_tie(row(3, viol=dict(collision=1)))], [row(3)], [])
    assert bad

