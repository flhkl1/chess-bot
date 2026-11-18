"""The deployment loop's bookkeeping for one robot, ported from Kripner's chess/sim/eval_e2e.py (which
runs it for many simulated worlds in lockstep). No I/O and no clock here, so it can be tested alone.

Each control tick the arm executes one queued action. When a chunk arrives, the next plan is started
right away from the current observation (a "prefetch"), with real-time chunking (RTC): the part of the
current chunk that is still queued is passed to the policy so the new chunk continues it. When the new
chunk lands, the actions that ran while it was computed are skipped. If the queue drains before it
lands, the arm holds its last target. Stage switching: each plan scores {current stage, next stage};
the next stage takes over after it wins `switch_wins` times in a row.
"""

from collections import deque

import numpy as np

STAGES = ("approach", "pick", "transport", "place", "home")


def stage_after(stage_i: int, wins: int, next_wins: bool, n_stages: int = len(STAGES), switch_wins: int = 2):
    """One stage vote -> (stage_i, wins). Pure, so a planner thread can compute it and the loop apply it."""
    if stage_i >= n_stages - 1:
        return stage_i, 0
    if not next_wins:
        return stage_i, 0
    wins += 1
    return (stage_i + 1, 0) if wins >= switch_wins else (stage_i, wins)


class ChunkScheduler:
    def __init__(self, nact: int, stages=STAGES, switch_wins: int = 2):
        self.nact, self.stages, self.switch_wins = nact, tuple(stages), switch_wins
        self.queue = []          # actions still to execute
        self.n_last = 0          # length of the chunk the queue came from
        self.prev_raw = None     # that chunk, raw (1, chunk_size, A), for RTC's leftover
        self.qlen_at_fire = None  # queue length when the prefetch in flight was started; None = none
        self.stage_i = 0
        self.wins = 0

    # --- planning
    def needs_fresh_plan(self) -> bool:
        return not self.queue and self.qlen_at_fire is None

    def take_fresh(self, raw, acts):
        self.queue, self.n_last, self.prev_raw = list(acts), len(acts), raw

    def can_prefetch(self) -> bool:
        return self.qlen_at_fire is None and bool(self.queue) and self.prev_raw is not None

    def start_prefetch(self):
        """Mark a plan in flight; returns the previous raw chunk's not-yet-executed part (RTC leftover)."""
        consumed = self.n_last - len(self.queue)
        self.qlen_at_fire = len(self.queue)
        return self.prev_raw[:, consumed:, :]

    def finish_prefetch(self, raw, acts):
        k_exec = self.qlen_at_fire - len(self.queue)
        self.queue, self.n_last, self.prev_raw = list(acts[k_exec:]), len(acts), raw
        self.qlen_at_fire = None

    @property
    def in_flight(self) -> bool:
        return self.qlen_at_fire is not None

    # --- acting
    def pop_action(self):
        """The next action, or None: hold the last target (a plan is in flight)."""
        return self.queue.pop(0) if self.queue else None

    # --- stages
    @property
    def stage(self) -> str:
        return self.stages[self.stage_i]

    @property
    def is_last_stage(self) -> bool:
        return self.stage_i == len(self.stages) - 1

    def vote(self, next_wins: bool) -> None:
        self.stage_i, self.wins = stage_after(self.stage_i, self.wins, next_wins, len(self.stages), self.switch_wins)

    def set_stage(self, stage_i: int, wins: int) -> None:
        self.stage_i, self.wins = stage_i, wins


class HomeDetector:
    """The five arm joints within `tol_deg` of READY for `settle_ticks` ticks in a row (the end of a move,
    as in the demonstrations: Kripner's HOME_TOL_DEG = 2, HOME_SETTLE_S = 0.5)."""

    def __init__(self, ready_deg5, tol_deg: float = 2.0, settle_ticks: int = 8):
        self.ready = np.asarray(ready_deg5, dtype=float)
        self.tol = tol_deg
        self.recent = deque(maxlen=settle_ticks)

    def update(self, state_deg5) -> bool:
        self.recent.append(bool(np.all(np.abs(np.asarray(state_deg5, float)[:5] - self.ready) <= self.tol)))
        return len(self.recent) == self.recent.maxlen and all(self.recent)
