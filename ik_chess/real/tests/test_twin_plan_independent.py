"""#330: a Twin's plan must not depend on the plans made before it on the same twin (the planner is deterministic code, so identical inputs must give a BIT-identical joint stream).

Trace (offset agent, jobs 6929 / 6944 / 6980): what carried over was the WORLD MjData and the world RNG, not planner state: after a plan, w.d.qvel (1.9e-10), w.d.qacc_warmstart (5e-11), w.d.time and the
piece start yaws that setup() draws from w.rng all differ from a fresh twin; copying all of w.d from a fresh twin made the next plan bit-identical, neutralising the IK Kin's data and the clearance copy did not."""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import chess
import numpy as np
import pytest

from real.config import Config
from real.tests.test_boardlayout import make_model
from real.twin import Twin


def _twin():
    return Twin(Config(arm="extended"), make_model("black", cx=0.0, cy=242.4, yaw_files=180.0, z=0.0235 * 1000))


B = chess.Board()
B.push_uci("e2e4")
MV = chess.Move.from_uci("e7e5")
PLUS2 = lambda t: {"e7": t.L.square_xy("e7") + np.array([0.002, 0.0])}                                   # noqa: E731
TIGHT = lambda t: {"e7": t.L.square_xy("e7") + np.array([0.0045, -0.002]), "d7": t.L.square_xy("d7") + np.array([0.003, 0.002])}      # noqa: E731


@pytest.fixture(scope="module")
def reference():
    t = _twin()
    return t.plan_move(B, MV, t.ready_q(), PLUS2(t))


@pytest.mark.parametrize("first", ["other plan", "failed plan", "same plan"])
def test_the_plan_after_other_plans_is_bit_identical_to_a_fresh_twins(reference, first):
    t = _twin()
    if first == "other plan":
        t.plan_move(B, MV, t.ready_q(), None)
    elif first == "failed plan":
        t.plan_move(B, MV, t.ready_q(), TIGHT(t))
    else:
        t.plan_move(B, MV, t.ready_q(), PLUS2(t))
    p = t.plan_move(B, MV, t.ready_q(), PLUS2(t))
    assert (p.ok, p.why) == (reference.ok, reference.why)
    assert p.traj.shape == reference.traj.shape
    assert np.array_equal(p.traj, reference.traj), f"max |diff| {float(np.abs(p.traj - reference.traj).max()):.3e} rad after a '{first}' on the same twin"


@pytest.fixture(scope="module")
def reference_plain():
    t = _twin()
    return t.plan_move(B, MV, t.ready_q(), None)


@pytest.mark.parametrize("failing", ["e7e5", "g8f6"])
def test_the_plan_after_a_plan_that_failed_in_plan_grasp_is_bit_identical_to_a_fresh_twins(reference_plain, failing):
    """Integ 2026-11-28: after a plan that FAILED in plan_grasp the same twin's e7e5 had 548 samples against a fresh twin's 568: the Skills object carried the grasp-search state (gh_bump stays at the last, highest bump tried).
    The failure is FORCED here (plan_descent finds no descent for any bump, as an unreachable grasp does), not borrowed from a move the planner happens to fail: the planner keeps improving (#357 made g8f6 and g8h6 plan
    fine and the old premise went stale)."""
    t = _twin()
    calls = []
    t.mo.plan_descent = lambda *a, **k: calls.append(a[0]) or None
    bad = t.plan_move(B, chess.Move.from_uci(failing), t.ready_q(), None)
    del t.mo.plan_descent                                        # the instance attribute goes: the class method is back
    assert calls, "the forced failure never fired: no grasp was attempted"
    assert not bad.ok and "IK infeasible" in bad.why, (bad.ok, bad.why)
    assert t.mo.gh_bump > 0.0, "the premise: a failed grasp search leaves gh_bump raised on the Skills object"
    p = t.plan_move(B, MV, t.ready_q(), None)
    assert p.ok and (p.ok, p.why) == (reference_plain.ok, reference_plain.why), (p.ok, p.why)
    assert p.traj.shape == reference_plain.traj.shape, f"{p.traj.shape[0]} samples after the failed {failing}, {reference_plain.traj.shape[0]} on a fresh twin"
    assert np.array_equal(p.traj, reference_plain.traj)
