"""#232: a grasp or put-down that keeps less than PREF_CLEAR (5 mm) to its neighbours is planned again with other approach tilts / headings / jaw openings / housing steering, and the plan with
the largest neighbour clearance is kept. The planner's floors (min_clear, nb_min) are untouched: a variant passes the same gates as the plain plan.

Part 1: the selection logic on a stub (no simulator). Part 2: the real planner on a crowded grasp (the simulator)."""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
from types import SimpleNamespace

import numpy as np
import pytest

from ik_chess import motion as M


class Stub(M.Motion):
    """A Motion without a world: only the clearance-search plumbing."""
    def __init__(self, results):
        self.results = list(results)            # nb (m) or None per variant, in CLEAR_VARIANTS order
        self.calls = []
        self.clear_search, self.wide_search, self.yaw_offset, self.open_extra = True, False, 0.0, 0.009
        self.gh_bias, self.lean_search, self.slide_in = 0.0, False, False
        self.cl = SimpleNamespace(housing_veto=0.002, n_calls=0)
        self.kin = SimpleNamespace(n_res=0)
        self.clear_alts = []
        self.log = lambda *a: None

    def _plan_nb(self, kind, name, p):
        return -1.0 if p is None else p["nb"] - (10.0 if p.get("blocked") else 0.0)

    def fn(self):
        self.calls.append((self.wide_search, round(float(np.degrees(self.yaw_offset)), 2), self.open_extra, self.cl.housing_veto))
        nb = self.results[len(self.calls) - 1] if len(self.calls) <= len(self.results) else None
        return None if nb is None else dict(clear=nb, nb=nb, tilt=0, yaw=0.0)


def plan(nb, blocked=False):
    return dict(clear=nb, nb=nb, tilt=0, yaw=0.0, **({"blocked": True} if blocked else {}))


def test_a_plan_with_5_mm_to_the_neighbours_is_not_searched():
    s = Stub([0.02])
    p = plan(0.0051)
    assert s._clear_search("grasp", "pd7", p, s.fn) is p and s.calls == [] and s.clear_alts == []


def test_the_largest_neighbour_clearance_wins_and_the_search_stops_at_5_mm():
    s = Stub([0.0015, 0.0032, 0.0021, 0.0055, 0.009])
    out = s._clear_search("grasp", "pd7", plan(0.00064), s.fn)
    assert out["nb"] == 0.0055 and len(s.calls) == 4, "stops at the first variant that reaches 5 mm"
    a = s.clear_alts[0]
    assert a["chosen"] == M.CLEAR_VARIANTS[3][0] and a["nb_mm"] == 5.5 and a["tried"][0] == dict(name="default", nb_mm=0.64) and len(a["tried"]) == 5


def test_the_plain_plan_stays_when_no_variant_beats_it():
    s = Stub([0.0005] * len(M.CLEAR_VARIANTS))
    p = plan(0.0021)
    out = s._clear_search("place", "pd7", p, s.fn)
    assert out is p and len(s.calls) == len(M.CLEAR_VARIANTS) and s.clear_alts[0]["chosen"] == "default"


def test_a_blocked_plain_plan_loses_to_any_unblocked_variant():
    s = Stub([0.0008])
    out = s._clear_search("grasp", "pd7", plan(0.003, blocked=True), s.fn)
    assert not out.get("blocked") and out["nb"] == 0.0008


def test_variants_that_find_nothing_are_recorded_and_skipped():
    s = Stub([None, 0.006])
    out = s._clear_search("grasp", "pd7", plan(0.001), s.fn)
    assert out["nb"] == 0.006 and s.clear_alts[0]["tried"][1]["nb_mm"] is None


def test_the_settings_of_each_variant_apply_and_are_restored():
    s = Stub([0.001] * len(M.CLEAR_VARIANTS))
    s._clear_search("grasp", "pd7", plan(0.0005), s.fn)
    assert s.calls[0] == (True, 0.0, 0.009, 0.03)                     # every tilt, and the wrist housing steers like any arm geom in every variant
    assert s.calls[1][1] == 5.0 and s.calls[5][1] == 2.5              # heading grids
    assert s.calls[2][2] == 0.006 and s.calls[3][2] == 0.004          # jaw opening never wider than before
    assert all(c[3] == 0.03 for c in s.calls)
    assert (s.wide_search, s.yaw_offset, s.open_extra, s.cl.housing_veto) == (False, 0.0, 0.009, 0.002)


def test_a_variant_never_widens_the_jaws_of_a_retry_that_narrowed_them():
    s = Stub([0.001] * len(M.CLEAR_VARIANTS))
    s.open_extra = 0.0025
    s._clear_search("grasp", "pd7", plan(0.0005), s.fn)
    assert all(c[2] == 0.0025 for c in s.calls)


def test_no_recursion_and_it_can_be_switched_off():
    s = Stub([0.02])
    s.clear_search = False
    p = plan(0.0005)
    assert s._clear_search("grasp", "pd7", p, s.fn) is p and s.calls == []
    s.clear_search, s._in_clear_search = True, True
    assert s._clear_search("grasp", "pd7", p, s.fn) is p and s.calls == []


def test_the_report_lists_the_closest_approach_per_kind_and_warns_under_5_mm():
    from real.twin import clearance_report, clearance_lines
    mo = SimpleNamespace(clear_log=[("approach", 12.0), ("carry", 3.2), ("carry", 2.4), ("retreat", 9.0)],
                         clear_alts=[dict(kind="grasp", piece="pd7", chosen="jaws 4 mm wider than the piece", nb_mm=3.1, tried=[dict(name="default", nb_mm=0.64), dict(name="every approach tilt", nb_mm=0.9)])])
    c = clearance_report(mo)
    assert c["min_mm"] == 2.4 and c["kind"] == "carry" and c["by_kind"]["approach"] == 12.0
    lines = clearance_lines(SimpleNamespace(clearance=c))
    assert "2.40 mm" in lines[0] and "jaws 4 mm wider" in lines[1]
    assert lines[-1].startswith("  WARNING clearance 2.40 mm < 5 mm")
    ok = clearance_lines(SimpleNamespace(clearance=clearance_report(SimpleNamespace(clear_log=[("carry", 8.0)], clear_alts=[]))))
    assert not any("WARNING" in l for l in ok)
    assert clearance_lines(SimpleNamespace(clearance=clearance_report(SimpleNamespace(clear_log=[], clear_alts=[])))) == []


def test_the_runner_logs_the_clearance_of_every_plan_and_never_stops_for_it():
    """Session.execute (dry): the closest approach, the alternatives and the WARNING reach the run log and the event stream; a move under 5 mm still executes."""
    from real import session as S
    from real.twin import clearance_report
    mo = SimpleNamespace(clear_log=[("approach", 1.2)], clear_alts=[dict(kind="grasp", piece="pd7", chosen="default", nb_mm=1.2, tried=[dict(name="default", nb_mm=1.2), dict(name="every approach tilt", nb_mm=1.0)])])
    plan = SimpleNamespace(clearance=clearance_report(mo), summary=lambda: "plan", name="move d7d6", ok=True, traj=np.zeros((3, 6)), dt=0.05, why="")
    lines, events = [], []
    me = SimpleNamespace(out=lambda s: lines.append(s), event=lambda kind, **kw: events.append((kind, kw)), estop=SimpleNamespace(check=lambda: None), _move_deadline=None, _sim_move_s=0.0, scale=1.0, mode=S.DRY, _sim_q=None)
    assert S.Session.execute(me, plan) == []
    assert any("WARNING clearance 1.20 mm < 5 mm" in l for l in lines)
    ev = dict(events)["clearance"]
    assert ev["min_mm"] == 1.2 and ev["worst_path"] == "approach" and ev["searched"][0]["piece"] == "pd7"


def test_the_plan_is_scored_with_the_housing_as_a_plain_minimum_and_the_veto_is_restored():
    """The planner's own checks let the camera housing only VETO (closer than 2 mm). The search scores a plan by what the trace measures: the housing counts at any distance within MOUNT_REACH."""
    seen = []

    class S(M.Motion):
        def __init__(self):
            self.cl = SimpleNamespace(housing_veto=M.HOUSING_VETO)
            self.grasp_plan, self.rel = dict(g_hold=0.1), None

        def check(self, q, held=None, rel=None, ignore=()):
            seen.append(self.cl.housing_veto)
            return 0.0031

        def with_g(self, qs, g):
            return qs
    s = S()
    nb = s._plan_nb("grasp", "pd7", dict(qs=[0], g_open=0.5))
    assert nb == 0.0031 and seen == [M.MOUNT_REACH] and s.cl.housing_veto == M.HOUSING_VETO
    assert s._plan_nb("grasp", "pd7", dict(qs=[0], g_open=0.5, blocked=True)) < -9.0 and s._plan_nb("place", "pd7", None) == -1.0


# ---- the search must never make a move worse than the plain plan (#232, coordinator's gate) -------------------------------------------------
def _p(ok=True, alts=1):
    return SimpleNamespace(ok=ok, traj=np.zeros((4, 6)) if ok else np.zeros((0, 6)), clearance=dict(min_mm=3.0, kind="carry", by_kind={}, target_mm=5.0, alternatives=[dict()] * alts))


def _m(mm, **phases):
    return dict(non_min_mm=mm, non_by_phase=phases or dict(descent=mm))


def _choose(searched, plain, ms, mp):
    from real.twin import choose_not_worse
    return choose_not_worse(searched, plain, lambda p: ms if p is searched else mp)


def test_game1_oo_regression_is_rejected():
    """game 1 O-O: plain 3.91 mm at the release, searched 0.74 mm there: the plain plan runs."""
    s, p = _p(), _p()
    out = _choose(s, p, _m(0.74, release=0.74, descent=6.0), _m(3.91, release=3.91, descent=3.9))
    assert out is p and out.clearance["verified"]["kept"] == "plain" and out.clearance["alternatives"] == [] and out.clearance["rejected_alternatives"]
    assert out.clearance["verified"]["searched_mm"] == 0.74 and out.clearance["verified"]["plain_mm"] == 3.91


def test_an_improvement_everywhere_is_kept():
    s, p = _p(), _p()
    out = _choose(s, p, _m(2.98, descent=2.98, retreat=9.0), _m(1.63, descent=1.63, retreat=9.0))
    assert out is s and out.clearance["verified"]["kept"] == "searched"


def test_a_better_overall_minimum_with_a_phase_that_got_worse_under_the_target_is_rejected():
    s, p = _p(), _p()
    out = _choose(s, p, _m(2.0, descent=2.5, release=2.0), _m(1.9, descent=1.9, release=4.5))
    assert out is p, "the release fell from 4.5 to 2.0 mm (both under the 5 mm target): worse in that phase"


def test_a_phase_that_stays_above_the_target_may_change():
    s, p = _p(), _p()
    out = _choose(s, p, _m(4.0, descent=4.0, retreat=5.2), _m(1.9, descent=1.9, retreat=30.0))
    assert out is s


def test_the_searched_plan_never_replaces_a_plain_plan_it_cannot_match():
    s, p = _p(ok=False), _p()
    assert _choose(s, p, None, _m(2.0)) is p
    s2, p2 = _p(), _p(ok=False)
    assert _choose(s2, p2, _m(2.0), None) is s2


def test_equal_clearance_keeps_the_searched_plan_only_within_the_measurement_noise():
    s, p = _p(), _p()
    assert _choose(s, p, _m(1.60), _m(1.63)) is s
    s, p = _p(), _p()
    assert _choose(s, p, _m(1.50), _m(1.63)) is p



def test_the_work_budget_ends_the_search_deterministically_between_variants():
    """The budget counts work (IK residual evaluations + 20 x clearance evaluations), not seconds. Each stub variant spends 50 clearance evaluations = 1000 work; with 1500 of budget the first two run (checked before each) and the third is not started."""
    s = Stub([0.0011] * len(M.CLEAR_VARIANTS))
    orig = s.fn

    def fn():
        s.cl.n_calls += 50
        return orig()
    old = M.CLEAR_SEARCH_MAX_EVALS
    M.CLEAR_SEARCH_MAX_EVALS = 1500
    try:
        s._clear_search("grasp", "pd7", plan(0.0005), fn)
    finally:
        M.CLEAR_SEARCH_MAX_EVALS = old
    assert len(s.calls) == 2
    assert "work budget" in s.clear_alts[0]["tried"][-1]["why"]


def test_the_work_budget_is_also_enforced_inside_a_variant_for_an_unreachable_square():
    """The surface agent's case (plan_descent on a ridge surface ran past 10 minutes inside ONE variant): `_over_budget` is what each heading of a column search checks; it counts IK residuals and clearance calls, flags the hit and
    stays False when no search is running."""
    s = Stub([0.001])
    assert s._over_budget() is False and not getattr(s, "_budget_hit", False)
    s._cs_limit = s._work() + 1000
    assert s._over_budget() is False
    s.kin.n_res += 1001                                   # an unreachable square: thousands of failing IK solves, no clearance call at all
    assert s._over_budget() is True and s._budget_hit is True
    s._cs_limit = None
    assert s._over_budget() is False


def test_the_grasp_height_ladder_climbs_in_even_steps_from_the_base_height():
    """#342: the ladder of grasp heights the pick walks when the gripper body blocks every heading. It starts at the tuned height, rises strictly, and reaches 9 mm (before the tall-piece
    scale): the level-carriage Nh5 of lean B-wood board 2 has no grasp at 0 / 3 / 6 mm and a roomy one at 9 mm. No floor is touched: every step is planned against the same min_clear / nb_min."""
    b = M.GRASP_BUMPS
    assert b[0] == 0.0 and all(y > x for x, y in zip(b, b[1:])) and b[-1] >= 0.009
    steps = np.diff(b)
    assert np.allclose(steps, steps[0]), steps
    assert M.MIN_CLEAR == 0.0006
