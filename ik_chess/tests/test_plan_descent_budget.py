"""A planner must always return or refuse within its budget (from the board-surface agent, #201; the stack of a 10-minute stall was solve <- ik_path <- column <- _plan_descent <- one variant of the #232 clearance search).
`plan_descent` for a target the arm cannot reach (0.8 m beyond the board) must come back (a plan or None) within WALL_LIMIT_S, whatever the clearance search does. The search budget (CLEAR_SEARCH_MAX_EVALS: IK
residual evaluations + 20 x clearance evaluations) is checked INSIDE every variant, not only between them. The wall-clock limit here is only this test's assertion, never a planner behaviour switch. Run from ik_chess/ under dibs (a world is about 1 GB)."""
import sys
import time
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402

WALL_LIMIT_S = 150.0
from ik_chess.world import SimWorld  # noqa: E402


@pytest.mark.parametrize("clear_search", [True, False])
def test_plan_descent_returns_or_refuses_within_the_budget_on_an_unreachable_square(clear_search):
    L = layout_for(0.0309, "short")
    w = SimWorld(L, seed=1, arm="short", offset_frac=0.0)
    w.reset_arms()
    mo = Skills(w, 0, log=lambda *a: None)
    mo.clear_search = clear_search
    name = next(n for n in w.names if n.endswith("_P_3"))
    far = np.asarray(L.square_xy("a8"), float) + np.array([0.0, 0.8])
    seed = mo.ready_pose()[:5]
    t = time.time()
    plan = mo.plan_descent(name, far, seed, mo.z_top)
    dt = time.time() - t
    assert plan is None or plan.get("blocked"), "an unreachable square must be refused, not planned"
    assert dt < WALL_LIMIT_S, f"plan_descent took {dt:.0f} s against the {WALL_LIMIT_S:.0f} s limit"
