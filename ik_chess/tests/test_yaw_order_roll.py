"""#422: does `Motion.yaw_order` rank the jaw headings by the roll they need with the right sign?
Forward kinematics of the long arm in a vertical pose (exact, max fit error 0.00 deg): jaw heading = roll - pan + const. `yaw_order` assumed heading = pan + roll + const, so for a target whose pan differs from the
current pan by d it names the "keep the roll" heading wrong by 2 d (46 deg for d = 0.4 rad). The default path is unchanged here (the planner decides, #426): its test is a strict xfail; the IK_ROLL_SELECT path must be right.
Run from ik_chess/ through dibs (one world, ~1 GB): MUJOCO_GL=osmesa python -m pytest tests/test_yaw_order_roll.py -q"""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import sys
from pathlib import Path

import chess
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "ik_chess"), str(ROOT / "ik_chess" / "scripts")]


@pytest.fixture(scope="module")
def rig():
    import matrix_check as MC
    import scorecard as SC
    from ik_chess.motion import Skills
    from ik_chess.world import SimWorld
    L = SC.make_layout("long", "b57", MC.resolve_set("measured"), SC.NEAR_GAP[("long", "b57")], SC.RISER_MM[("long", "b57")] * 1e-3, "team")
    w = SimWorld(L, seed=1, arm=MC.ARMS["long"], offset_frac=0.0, knight_tidy=True)
    w.setup(chess.Board())
    w.reset_arms()
    mo = Skills(w, 0, log=None)
    kin = w.kins[0]
    x0, y0, yaw = L.robots[0]
    fwd = np.array([-np.sin(np.deg2rad(yaw)), np.cos(np.deg2rad(yaw))])
    p = np.array([kin.pan_xy[0] + 0.25 * fwd[0], kin.pan_xy[1] + 0.25 * fwd[1], 0.12])
    q0 = None
    for sd in ([0.0, 0.2, 0.6, 1.0, 0.0], [0.0, -0.5, 0.3, 1.4, 0.0], [0.0, 0.5, 0.7, 0.5, 0.0]):
        q, e, te, he = kin.solve(p, 0.0, 0.0, np.array(sd), iters=80)
        if e < 1e-3 and te < 1.0:
            q0 = q
            break
    assert q0 is not None, "no vertical pose"
    return w, mo, kin, q0, yaw


def _target(rig, d_pan, rng=0.25):
    """(xy of a point at pan q0 + d_pan, the true heading of the jaw after turning ONLY the pan by d_pan, with the roll kept)."""
    w, mo, kin, q0, yaw = rig
    pan_t = q0[0] + d_pan
    lx, ly = -np.sin(pan_t) * rng, np.cos(pan_t) * rng              # pan_for(xy) = -atan2(lx, ly)
    c, s = np.cos(np.deg2rad(yaw)), np.sin(np.deg2rad(yaw))
    xy = kin.pan_xy + np.array([c * lx - s * ly, s * lx + c * ly])
    assert abs(mo.pan_for(xy) - pan_t) < 1e-9
    q = q0.copy()
    q[0] = pan_t
    return xy, kin.tilt_yaw_deg(q)[1]


def _grid_distance(a, b):
    return abs((a - b + np.pi) % (2 * np.pi) - np.pi)


def _top(rig, xy, monkeypatch, roll_select):
    from ik_chess import motion as M
    w, mo, kin, q0, yaw = rig
    monkeypatch.setattr(M, "ROLL_SELECT", roll_select)
    monkeypatch.setattr(M, "ROLL_HOME_W", 0.0)             # nothing but "keep the current roll"
    monkeypatch.setattr(mo, "q_now", lambda: np.append(q0, 0.3))
    return float(mo.yaw_order(M.YAWS, xy)[0])


@pytest.mark.parametrize("d_pan", [0.4, -0.4, 0.2])
def test_roll_select_ranking_names_the_keep_the_roll_heading(rig, monkeypatch, d_pan):
    xy, h_true = _target(rig, d_pan)
    top = _top(rig, xy, monkeypatch, True)
    assert _grid_distance(top, h_true) <= np.deg2rad(5.0) + 1e-9, f"top heading {np.degrees(top):.0f} deg, FK says {np.degrees(h_true):.0f} deg"


@pytest.mark.xfail(strict=True, reason="#422: main's yaw_order assumes heading = pan + roll + const; FK says roll - pan + const (the planner decides whether the default ranking changes, see PR #426)")
def test_default_ranking_names_the_keep_the_roll_heading(rig, monkeypatch):
    xy, h_true = _target(rig, 0.4)
    top = _top(rig, xy, monkeypatch, False)
    assert _grid_distance(top, h_true) <= np.deg2rad(5.0) + 1e-9, f"top heading {np.degrees(top):.0f} deg, FK says {np.degrees(h_true):.0f} deg"
