"""A planner must always return or refuse within its budget (from the board-surface agent, #201; the stack of a 10-minute stall was solve <- ik_path <- column <- _plan_descent <- one variant of the #232
clearance search). `plan_descent` for a target the arm cannot reach (0.8 m beyond the board) must come back with a refusal and spend a bounded, machine-independent amount of work: the evaluation count
(IK residual evaluations + 20 x clearance evaluations), not the wall time. Run from ik_chess/ under dibs (a world: 1.5 GB)."""
import sys
import time
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402


PLAIN_PLAN_EVALS = 2_079_360          # measured, bit-identical on every run: the plain plan alone for this target (no heading solves; ~31 s idle, ~200 s on a loaded runner)


def _refuse(clear_search):
    L = layout_for(0.0309, "short")
    w = SimWorld(L, seed=1, arm="short", offset_frac=0.0)
    w.reset_arms()
    mo = Skills(w, 0, log=lambda *a: None)
    mo.clear_search = clear_search
    name = next(n for n in w.names if n.endswith("_P_3"))
    far = np.asarray(L.square_xy("a8"), float) + np.array([0.0, 0.8])
    seed = mo.ready_pose()[:5]
    w0, t = mo._work(), time.time()
    plan = mo.plan_descent(name, far, seed, mo.z_top)
    return plan, mo._work() - w0, time.time() - t


def test_plan_descent_refuses_an_unreachable_square_within_the_evaluation_budget(record_property):
    """The property is deterministic and does not depend on the machine: the planner's work (IK residual evaluations + 20 x clearance evaluations, `Skills._work`) for a target the arm cannot reach is
    (1) the same with the clearance search on and off (an unreachable square has nothing to improve: no variant runs, #307) and (2) bounded: it stays within 1.25 x the plain plan's own measured cost. The wall time
    is recorded, never asserted (a loaded runner took 200 s for what takes 31 s idle; a hang is caught by the heavy runner's kill timeout, ci/heavy.py file_timeout, not by a number here). The clearance
    search's own cap, CLEAR_SEARCH_MAX_EVALS, is inside every variant and is covered by tests/test_clearance_search.py."""
    on, w_on, t_on = _refuse(True)
    off, w_off, t_off = _refuse(False)
    record_property("evaluations_search_on", int(w_on))
    record_property("evaluations_search_off", int(w_off))
    record_property("wall_s_search_on", round(t_on, 1))
    record_property("wall_s_search_off", round(t_off, 1))
    print(f"plan_descent unreachable: search on {w_on} evaluations {t_on:.1f} s ({1000 * t_on / max(w_on, 1):.4f} ms each), search off {w_off} evaluations {t_off:.1f} s")
    for plan in (on, off):
        assert plan is None or plan.get("blocked"), "an unreachable square must be refused, not planned"
    assert w_on == w_off, f"the clearance search spent {w_on - w_off} evaluations on a refused target"
    assert w_on <= 1.25 * PLAIN_PLAN_EVALS, f"plan_descent spent {w_on} evaluations, the plain plan is {PLAIN_PLAN_EVALS}"
