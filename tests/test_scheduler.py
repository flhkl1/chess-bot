"""The deployment loop's bookkeeping (Kripner's eval_e2e, one robot): queue, prefetch splice, stages, home."""

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "robot"))
from scheduler import ChunkScheduler, HomeDetector  # noqa: E402

NACT, CHUNK = 10, 50


def chunk(start):
    raw = np.arange(start, start + CHUNK, dtype=float).reshape(1, CHUNK, 1)
    acts = [np.array([v]) for v in raw[0, :NACT, 0]]
    return raw, acts


def test_fresh_plan_then_actions_in_order():
    s = ChunkScheduler(NACT)
    assert s.needs_fresh_plan()
    s.take_fresh(*chunk(0))
    assert not s.needs_fresh_plan()
    assert [float(s.pop_action()[0]) for _ in range(3)] == [0.0, 1.0, 2.0]


def test_prefetch_leftover_and_splice_skip_what_ran_meanwhile():
    s = ChunkScheduler(NACT)
    s.take_fresh(*chunk(0))
    s.pop_action()
    s.pop_action()                       # 2 consumed when the prefetch fires
    assert s.can_prefetch()
    left = s.start_prefetch()
    assert left.shape == (1, CHUNK - 2, 1) and left[0, 0, 0] == 2.0
    assert not s.can_prefetch()          # one in flight at a time
    for _ in range(3):
        s.pop_action()                   # 3 more run while the plan is computed
    s.finish_prefetch(*chunk(100))
    assert float(s.pop_action()[0]) == 103.0   # the new chunk minus the 3 that ran meanwhile
    assert len(s.queue) == NACT - 4


def test_underrun_holds_then_a_late_plan_lands_empty():
    s = ChunkScheduler(NACT)
    s.take_fresh(*chunk(0))
    s.start_prefetch()
    for _ in range(NACT):
        assert s.pop_action() is not None
    assert s.pop_action() is None        # queue drained, plan in flight: hold the last target
    assert not s.needs_fresh_plan()      # do not plan twice
    s.finish_prefetch(*chunk(100))       # arrives after all 10 of its actions are stale
    assert s.queue == [] and s.needs_fresh_plan()


def test_stage_switch_needs_two_wins_in_a_row():
    s = ChunkScheduler(NACT)
    assert s.stage == "approach"
    s.vote(True)
    s.vote(False)                        # a loss resets the count
    s.vote(True)
    assert s.stage == "approach"
    s.vote(True)
    assert s.stage == "pick"
    for _ in range(6):
        s.vote(True)
    assert s.stage == "home" and s.is_last_stage
    s.vote(True)
    assert s.stage == "home"             # nothing after home


def test_home_detector_needs_the_whole_window():
    ready = np.zeros(5)
    h = HomeDetector(ready, tol_deg=2.0, settle_ticks=3)
    assert not h.update(np.full(5, 1.0))
    assert not h.update(np.full(5, 1.0))
    assert h.update(np.full(5, 1.0))
    assert not h.update(np.array([0, 0, 0, 0, 2.5]))  # one joint out of tolerance


def test_stage_after_is_pure_and_matches_vote():
    from scheduler import stage_after
    assert stage_after(0, 0, True) == (0, 1)
    assert stage_after(0, 1, True) == (1, 0)
    assert stage_after(2, 1, False) == (2, 0)
    assert stage_after(4, 1, True) == (4, 0)
    s = ChunkScheduler(NACT)
    s.set_stage(*stage_after(0, 1, True))
    assert s.stage == "pick"
