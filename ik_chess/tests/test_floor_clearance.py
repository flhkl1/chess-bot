"""The floor / table plane is part of the planner's collision model for the DISTAL arm geoms (gripper, jaws, wrist housing, camera), and parking never leaves the gripper low over the table.
With a side-mounted wrist housing the parked wrist roll matters: at roll 0.915 rad the housing sat 17.3 mm INTO the floor and the model (which excluded the floor) said 1000 mm; at roll 0 it clears by 13.6 mm.
(1) the model sees a distal geom below the floor, (2) go_home from every leftover roll parks with floor clearance above the gate and at the home pose's roll, (3) a whole ply never commands a stream
that dips a distal geom through the floor. The housing-on and centred-home variants run when those flags exist in the tree (skipped otherwise).
Run from ik_chess/: python -m pytest tests/test_floor_clearance.py -q"""
import sys
from pathlib import Path

import chess
import mujoco
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import motion  # noqa: E402
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.player import Player  # noqa: E402
from ik_chess.vision import Refiner  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402

SRC = (Path(__file__).resolve().parents[1] / "ik_chess")


def _flag_exists(name):
    return any(name in p.read_text() for p in SRC.glob("*.py"))


def _world(seed=3):
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=seed, arm="long", offset_frac=0.05, knight_tidy=True)
    w.reset_arms()
    return w, [Skills(w, k) for k in range(2)]


def _floor_clear_world(w, mo):
    best = 1.0
    for fg in mo.cl.floor_g:
        for g in mo.cl.distal_g:
            best = min(best, float(mujoco.mj_geomDistance(w.m, w.d, g, fg, 0.05, None)))
    return best


def test_model_sees_a_distal_geom_through_the_floor():
    w, mos = _world()
    mo = mos[0]
    assert mo.cl.floor_g and mo.cl.distal_g, "floor / distal geoms not found"
    q0 = mo.ready_pose().copy()
    tcp = mo.kin.fk(q0[:5])[0]
    p = np.array([tcp[0], tcp[1], 0.0])                                    # the TCP on the floor plane: the jaw tips are below it
    q5, e, te, he = mo.kin.solve(p, 0.0, 0.0, q0[:5], iters=80)
    q6 = np.append(q5, 0.3)
    d = mo.cl.min_dist(q6)                                                  # also leaves the kinematics of q6 in the model's scratch data
    fc = mo.cl.floor_clear(mo.cl.pd)
    assert fc < 0.0, f"the gripper is through the floor but floor_clear reports {fc * 1000:.1f} mm"
    assert d <= fc + 1e-9, "min_dist must include the floor term"


@pytest.mark.parametrize("housing", [False, True])
@pytest.mark.parametrize("home", ["side", "center"])
def test_parking_from_every_leftover_roll_clears_the_floor(monkeypatch, housing, home):
    if housing and not _flag_exists("IK_WRIST_HW"):
        pytest.skip("the wrist housing (IK_WRIST_HW) is not in this tree")
    if home == "center" and not _flag_exists("IK_HOME"):
        pytest.skip("the centred home (IK_HOME) is not in this tree")
    if housing:
        monkeypatch.setenv("IK_WRIST_HW", "1")
    if home == "center":
        monkeypatch.setenv("IK_HOME", "center")
    w, mos = _world()
    mo = mos[0]
    k = mo.k
    home_roll = float(w.home_q[k][4])
    gate = mo.min_clear
    lo, hi = mo.srv._joint_limits()
    for roll in np.linspace(lo[4] + 0.05, hi[4] - 0.05, 9):
        q = mo.ready_pose().copy()
        q[4] = roll
        mo.srv.set_pose(q)
        mo.at_home = False
        mo.q_open = None
        mo.go_home()
        mo.flush()
        qn = mo.q_now()
        assert abs(qn[4] - home_roll) < 0.02, f"parked at roll {qn[4]:.2f}, not the home pose's {home_roll:.2f} (left over {roll:.2f})"
        fc = _floor_clear_world(w, mo)
        assert fc >= gate, f"parked from leftover roll {roll:.2f}: distal geoms {fc * 1000:.1f} mm from the floor (gate {gate * 1000:.1f} mm)"


# housing=False now runs with Jack's real wrist camera (the sim default since #234): its box steers e7e5 to a wrist heading where a pawn sticks at release (#259). Strict xfail: it must go green when that is fixed.
# housing=True (the official hex-nut mount, IK_WRIST_HW=1) already failed the same way on main before the camera became the default (e2e4 "target e4 not occupied afterwards"), not caused by #234.
@pytest.mark.parametrize("housing", [pytest.param(False, marks=pytest.mark.xfail(strict=True, reason="#259: the camera box steers e7e5 to a heading where a pawn sticks at release")), True])
def test_a_ply_never_commands_a_stream_through_the_floor(monkeypatch, housing):
    if housing:
        if not _flag_exists("IK_WRIST_HW"):
            pytest.skip("the wrist housing (IK_WRIST_HW) is not in this tree")
        monkeypatch.setenv("IK_WRIST_HW", "1")           # set BEFORE the world is built
    w, mos = _world()
    pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=3))
    pl.adjust = False
    b = chess.Board()
    pl.reset(b)
    low = [1.0]

    def hook(srv):
        for mo in mos:
            low[0] = min(low[0], _floor_clear_world(w, mo))
    w.clock.hooks.append(hook)
    for uci in ("e2e4", "e7e5", "g1f3", "b8c6", "f1c4", "g8f6"):          # several plies by both arms, each ending at whatever wrist roll the move leaves
        mv = chess.Move.from_uci(uci)
        r = pl.play(b, mv)
        assert r.ok, (uci, r.phase, r.why)
        b.push(mv)
    assert low[0] >= 0.0, f"a commanded stream dipped a distal geom {-low[0] * 1000:.1f} mm through the floor"
