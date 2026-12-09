"""#598: Session.move_fast_first plans a move with the fast mover first (the rig's 2.5 s grasp-search budget) and hands it to the slow planner
(robot_move) only when the fast one cannot plan it. Pure unit tests: the fast planner and the slow one are stubs, no simulation."""
import types

import chess
import numpy as np
import pytest

from real import fastmove as FM
from real.session import DRY, FULL, HOVER, MoveReport, Session

MV = chess.Move.from_uci("e2e4")
Q = np.array([0.1, 0.2, 0.0, 0.0, 0.0, 0.3])


class _Plan:
    name = "fast e2e4"
    duration_s = 8.0

    def __init__(self):
        self.traj = np.tile(Q, (50, 1))


def _session(mode=FULL):
    s = Session.__new__(Session)
    s.mode, s.cfg, s.twin = mode, types.SimpleNamespace(), object()
    s.events, s.slow_calls, s.executed, s.said = [], [], [], []
    s.at_home = lambda q=None: False
    s.q_now = lambda: Q
    s.out = lambda m: s.said.append(m)
    s.event = lambda kind, **kw: s.events.append((kind, kw))
    s.execute = lambda plan: s.executed.append(plan)

    def slow(board, mv, offsets=None, from_here=False, verify=True, scan_offsets=None):
        s.slow_calls.append(dict(offsets=offsets, from_here=from_here, verify=verify, scan_offsets=scan_offsets))
        return MoveReport(mv.uci(), mode, None, True, note="slow")
    s.robot_move = slow
    return s


def test_the_fast_plan_moves_the_arm_and_the_slow_planner_is_not_asked(monkeypatch):
    seen = {}

    def plan(tw, board, mv, q0, cfg=None, **kw):
        seen.update(budget=FM.PLAN_BUDGET_S, kw=kw)
        return _Plan()
    monkeypatch.setattr(FM, "plan", plan)
    s = _session()
    rep = s.move_fast_first(chess.Board(), MV)
    assert rep.note.startswith("fast:") and s.slow_calls == [] and len(s.executed) == 1
    assert seen["budget"] == 2.5                                   # the rig's search budget while planning
    assert FM.PLAN_BUDGET_S == 2.5 and seen["kw"]["cap_s"] is None  # restored; the runner has no 10 s cap on planning + motion


def test_a_move_the_fast_mover_cannot_plan_goes_to_the_slow_planner_and_says_why(monkeypatch):
    def plan(*a, **k):
        raise FM.FastPlanError("promotion: not in the fast path")
    monkeypatch.setattr(FM, "plan", plan)
    s = _session()
    rep = s.move_fast_first(chess.Board(), MV, scan_offsets={"e2": (0.001, 0.002)}, verify=False)
    assert rep.note == "slow" and s.executed == []
    assert s.slow_calls == [dict(offsets=None, from_here=False, verify=False, scan_offsets={"e2": (0.001, 0.002)})]
    assert s.events[0][0] == "fast_fallback" and "promotion" in s.events[0][1]["why"]
    assert FM.PLAN_BUDGET_S == 2.5


def test_the_budget_is_restored_when_the_planner_dies_on_something_else(monkeypatch):
    def plan(*a, **k):
        raise RuntimeError("boom")
    monkeypatch.setattr(FM, "plan", plan)
    with pytest.raises(RuntimeError):
        _session().move_fast_first(chess.Board(), MV, budget_s=1.0)
    assert FM.PLAN_BUDGET_S == 2.5


def test_measured_offsets_reach_the_fast_planner_the_explicit_ones_winning(monkeypatch):
    got = {}
    monkeypatch.setattr(FM, "plan", lambda tw, b, mv, q0, cfg=None, **kw: got.update(kw) or _Plan())
    _session().move_fast_first(chess.Board(), MV, offsets={"e2": (0.0, 0.0)}, scan_offsets={"e2": (1.0, 1.0), "d2": (2.0, 2.0)})
    assert got["where"] == {"e2": (0.0, 0.0), "d2": (2.0, 2.0)}


@pytest.mark.parametrize("mode,kw", [(HOVER, {}), (FULL, {"from_here": True})])
def test_hover_mode_and_from_here_calls_never_use_the_fast_path(monkeypatch, mode, kw):
    monkeypatch.setattr(FM, "plan", lambda *a, **k: pytest.fail("the fast planner must not run"))
    s = _session(mode)
    assert s.move_fast_first(chess.Board(), MV, **kw).note == "slow"


def test_a_dry_run_takes_the_fast_path_too(monkeypatch):
    monkeypatch.setattr(FM, "plan", lambda *a, **k: _Plan())
    s = _session(DRY)
    assert s.move_fast_first(chess.Board(), MV).note.startswith("fast:")
