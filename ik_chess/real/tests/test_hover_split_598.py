"""#598: the hover / corrected-descent split of the fast mover (fastmove.plan_to_hover, corrected_where, replan_descent), on #597's harness (fake
twin, the real Replayer, ClampedServo with the rig's 6 deg goal clamp). Order under test: hover -> settle gate -> look -> corrected column."""
import types

import chess
import numpy as np
import pytest

from real import fastmove as FM
from real.tests import test_fastgrasp_597 as G
from real.tests.test_fastmove import G_OPEN, _fake_plan_job, _plan_twin, _q, _to_rest
from real.tests.test_safety_replay import trim_replayer


@pytest.fixture(autouse=True)
def _fake(monkeypatch):
    monkeypatch.setattr(FM, "_plan_job", _fake_plan_job)
    monkeypatch.setattr(FM, "_to_pose", _to_rest)
    FM.set_speeds(types.SimpleNamespace(joint_speed_dps=[G.PLAN_DPS] * 5, setup={"fast_column_dps": 10.0}))
    yield
    FM.set_speeds(None)


REST = np.r_[_q(0.6), G_OPEN]
MV = chess.Move.from_uci("g1f3")


def test_the_split_ends_where_the_column_begins():
    sp = FM.plan_to_hover(_plan_twin(), chess.Board(), MV, REST, q_end=REST)
    k = sp.plan.kinds
    assert k[sp.i_hover] == "move" and k[sp.i_hover + 1] == "approach"
    assert len(sp.hover.traj) == sp.i_hover + 1 and np.array_equal(sp.hover.traj[-1], sp.plan.traj[sp.i_hover])
    assert set(sp.hover.kinds) == {"move"} and sp.sq == "g1"
    assert FM.first_pick_square(chess.Board("8/8/8/3p4/2P5/8/8/8 b - - 0 1"), chess.Move.from_uci("d5c4")) == "c4"    # a capture picks the victim first


def test_the_budget_is_restored_and_a_plan_without_a_hover_is_refused(monkeypatch):
    FM.plan_to_hover(_plan_twin(), chess.Board(), MV, REST, q_end=REST, budget_s=0.7)
    assert FM.PLAN_BUDGET_S == 2.5
    monkeypatch.setattr(FM, "hover_tick", lambda p: None)
    with pytest.raises(FM.FastPlanError, match="no hover"):
        FM.plan_to_hover(_plan_twin(), chess.Board(), MV, REST, q_end=REST)
    assert FM.PLAN_BUDGET_S == 2.5


def test_corrected_where_moves_every_piece_by_the_looks_shift():
    tw = _plan_twin()
    b = chess.Board()
    w = FM.corrected_where(tw, b, {"g1": (0.01, 0.0)}, "g1", (0.014, -0.003))
    assert len(w) == 32 and w["g1"] == pytest.approx((0.014, -0.003)) and w["a8"] == pytest.approx((0.004, -0.003))


def test_hover_then_look_then_the_corrected_descent_reaches_the_grasp_on_the_clamped_plant():
    """The whole order on #597's plant: the hover section runs through the real Replayer (its end is the gate's tick), the arm is then where the
    plant left it, and the descent planned from THAT pose runs to the grasp with the goal never leading by the clamp and the jaw closing on
    the grasp (not 1 deg behind)."""
    tw = _plan_twin()
    sp = FM.plan_to_hover(tw, chess.Board(), MV, REST, q_end=REST)
    d = G.ClampedServo(sp.hover.traj[0])
    r = trim_replayer(d, grasp_trim=True, hold_down_cap=0.05, load_of=lambda q5: np.array([0.0, G.GRAV, 0.0, 0.0, 0.0]))
    r.run(sp.hover)
    q_here = np.r_[d.q[:5], sp.hover.traj[-1][5]]
    where = FM.corrected_where(tw, chess.Board(), {}, "g1", np.array([0.004, -0.002]))
    p2 = FM.replan_descent(_plan_twin(), chess.Board(), MV, q_here, where, q_end=REST)      # a fresh fake twin: plan() deletes its _sync on exit
    assert p2.kinds[0] in ("move", "approach") and "approach" in p2.kinds and p2.checkpoints
    assert np.abs(p2.traj[0][:5] - q_here[:5]).max() < np.radians(1.0), "the corrected plan must start where the arm is"
    d2 = G.ClampedServo(q_here)
    r2 = trim_replayer(d2, grasp_trim=True, hold_down_cap=0.05, load_of=lambda q5: np.array([0.0, G.GRAV, 0.0, 0.0, 0.0]))
    r2.trim_keep_close, r2.preclose_settle_ticks, r2.free_hold_window = True, 150, 60
    r2.hover_settle_ticks, r2.trim_load_per_deg = 150, G.KPD
    r2.run(p2)
    assert d2.leads and np.degrees(np.abs(np.array(d2.leads)).max()) <= 6.0 + 1e-6      # the clamp is never what moves the arm
