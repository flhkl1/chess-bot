"""#141: the planner's collision check sees the FOREARM pressing into the SHOULDER housing (before, the forearm was in no self-collision pair and the planned departure at the 103.3 mm rail base folded the elbow into the
shoulder: the sim's physics pushed them together at 12-14 N and the elbow stalled). Geometry only (fast) + the two moves that failed.  python -m pytest tests/test_forearm_self_collision.py -q"""
import itertools
import os
import sys
from pathlib import Path

import chess
import mujoco
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402


@pytest.fixture(scope="module")
def mo():
    L = layout_for(0.057, "long", border=0.025, robot_white=True, piece_set="fide_c02").with_(arm_raise=0.1033, board_thick=0.020)
    w = SimWorld(L, seed=3, arm="long", offset_frac=0.0)
    w.reset_arms()
    return Skills(w, 0, log=None)


def _pair_dist(mo, q5):
    cl = mo.cl
    pd = cl.pd
    pd.qpos[:] = mo.w.d.qpos
    for a, v in zip(cl.rb["qadr"][:5], q5):
        pd.qpos[a] = v
    mujoco.mj_kinematics(cl.pm, pd)
    return min(mujoco.mj_geomDistance(cl.pm, pd, g1, g2, 0.05, None) for g1 in cl.far_prox_g for g2 in cl.fore_g)


def test_the_forearm_and_the_shoulder_housing_are_a_checked_pair(mo):
    assert mo.cl.fore_g and mo.cl.far_prox_g
    names = {mo.cl.pm.body(int(mo.cl.pm.geom_bodyid[g])).name.split("_", 1)[-1] for g in mo.cl.far_prox_g}
    assert names == {"shoulder"}, names               # the upper arm is adjacent to the forearm: not a pair


def test_a_pose_with_the_forearm_inside_the_shoulder_is_a_collision_and_the_parked_and_ready_poses_are_not(mo):
    from ik_chess.arm import HI, HOME_Q, LO
    pen = None
    for lift, elb in itertools.product(np.linspace(LO[1], HI[1], 15), np.linspace(LO[2], HI[2], 15)):
        q5 = np.array([0.0, lift, elb, 0.0, 0.0])
        if _pair_dist(mo, q5) < -0.003:
            pen = q5
            break
    assert pen is not None, "no (lift, elbow) in the joint range puts the forearm inside the shoulder: the geometry changed, revisit the gate"
    d, who = mo.cl.min_dist(np.append(pen, 0.3), detail=True, floor=False)
    assert d < 0.0, (d, who)                          # the planner now reports the contact (before: the pair was invisible, d was the clearance to something else)
    assert who is not None and "shoulder" in who[2] + who[3] and "lower_arm" in who[2] + who[3], who
    d_home = mo.cl.min_dist(np.asarray(HOME_Q, float), floor=False)
    assert d_home > 0.005, d_home                     # the parking pose is not vetoed
    d_ready = mo.cl.min_dist(np.append(mo.ready_pose()[:5], 0.3), floor=False)
    assert d_ready > 0.005, d_ready


def _play(raise_mm, fen, uci):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
    import departure_sweep as D
    from ik_chess.player import Player
    L, b = D.build(fen, raise_mm)
    w = SimWorld(L, seed=11, offset_frac=0.02, arm="long", knight_tidy=True)
    w.reset_arms()
    m = Skills(w, 0, log=None)
    pl = Player(w, m, "oracle")
    pl.reset(b)
    return pl.play(b, chess.Move.from_uci(uci))


@pytest.mark.parametrize("raise_mm,fen,uci", [(103.3, chess.STARTING_FEN, "e2e4"), (5.5, chess.STARTING_FEN, "e2e4")])
def test_e2e4_executes_at_the_rail_base_heights_that_stalled(raise_mm, fen, uci):
    r = _play(raise_mm, fen, uci)
    assert r.ok, (raise_mm, r.phase, r.why)
