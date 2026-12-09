"""#598 on the long rig's own config (wooden set, 42 mm board; builds the real twin, MuJoCo): the hover / corrected-descent split of the fast mover.
  * the descent planned again from the hover with the piece found `SHIFT` mm off keeps the grasp where the look put it (within 1.5 mm, same
    jaw heading) and every tick of it clears the pieces at their corrected places (FM._clear, the same bound plan() enforces);
  * the search budget is real: a budget of 0 s refuses the move with "out of planning time".
Timings are printed (pytest -s), not asserted: they depend on the CPU, and a cold grasp-IK memo is the slow case."""
import os
import time
from pathlib import Path

import chess
import numpy as np
import pytest

from real import fastmove as FM

ROOT = Path(__file__).resolve().parents[3]
CFG = ROOT / "calib" / "ik_real_long.json"
pytestmark = pytest.mark.skipif(not (ROOT / "calib" / "piece_profiles_long.json").exists(), reason="needs the long rig's wooden-set profiles")
SHIFT = (0.004, -0.003)       # m: what the wrist look finds the piece off its square's centre


@pytest.fixture(scope="module")
def long_twin():
    from real.boardlayout import load_model
    from real.config import Config
    from real.twin import Twin
    cwd = os.getcwd()
    os.chdir(ROOT)
    try:
        cfg = Config.load(str(CFG))
        tw = Twin(cfg, load_model(cfg.board_model))
    finally:
        os.chdir(cwd)
    FM.set_speeds(cfg)
    yield cfg, tw
    FM.set_speeds(None)


def _rest(tw):
    q = np.asarray(tw.ready_q(), float).copy()
    q[4] = 0.0
    return q


@pytest.mark.parametrize("uci", ["e2e4", "g1f3", "d2d4"])
def test_the_corrected_descent_follows_the_look_and_clears_the_neighbours(long_twin, monkeypatch, uci):
    cfg, tw = long_twin
    monkeypatch.setattr(FM, "PLAN_BUDGET_S", 120.0)
    b, mv = chess.Board(), chess.Move.from_uci(uci)
    t0 = time.time()
    sp = FM.plan_to_hover(tw, b, mv, _rest(tw), q_end=_rest(tw), cap_s=None)
    t1 = time.time()
    q_h = sp.hover.traj[-1]
    xy0 = np.asarray(tw.L.square_xy(sp.sq), float)
    where = FM.corrected_where(tw, b, {}, sp.sq, xy0 + SHIFT)
    p2 = FM.replan_descent(tw, b, mv, q_h, where, q_end=_rest(tw), cap_s=None, budget_s=120.0)
    t2 = time.time()
    print(f"\n[{uci}] plan to the hover {t1 - t0:.2f} s, corrected re-plan {t2 - t1:.2f} s (this CPU)")
    c0, c1 = sp.plan.checkpoints[0][0], p2.checkpoints[0][0]
    g0 = np.asarray(tw.kin.fk(sp.plan.traj[c0][:5])[0], float)
    g1 = np.asarray(tw.kin.fk(p2.traj[c1][:5])[0], float)
    assert np.abs((g1 - g0)[:2] - SHIFT).max() < 0.0015, f"the grasp moved {np.round((g1 - g0)[:2] * 1000, 2)} mm for a {np.round(np.array(SHIFT) * 1000, 1)} mm look"
    assert abs(np.degrees(tw.kin.tilt_yaw_deg(p2.traj[c1][:5])[1] - tw.kin.tilt_yaw_deg(sp.plan.traj[c0][:5])[1])) < 20.0, "the jaw turned at the corrected grasp"
    # the descent's own clearance, re-checked from outside plan(): the pieces stand at the corrected places (tw._offsets, set by the last plan)
    rows, kinds = p2.traj[:c1 + 1], p2.kinds[:c1 + 1]
    assert FM._clear(tw, rows, kinds, (tw.player.sq2name[sp.sq],)) is None


def test_a_zero_search_budget_refuses_the_move(long_twin):
    cfg, tw = long_twin
    with pytest.raises(FM.FastPlanError, match="out of planning time"):
        FM.plan_to_hover(tw, chess.Board(), chess.Move.from_uci("e2e4"), _rest(tw), q_end=_rest(tw), cap_s=None, budget_s=0.0)
    assert FM.PLAN_BUDGET_S == 2.5
