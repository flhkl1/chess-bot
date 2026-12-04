"""#422: does `Motion.yaw_order` rank the jaw headings by the roll they need with the right sign?
Forward kinematics of the long arm in a vertical pose (exact, max fit error 0.00 deg): jaw heading = roll - pan + const. `yaw_order` assumed heading = pan + roll + const, so for a target whose pan differs from the
current pan by d it names the "keep the roll" heading wrong by 2 d (46 deg for d = 0.4 rad). This PR fixes the default ranking.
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


@pytest.fixture(scope="module", params=[("long", "b57"), ("stock", "team27")], ids=["long", "stock"])
def rig(request):
    arm, board = request.param
    import matrix_check as MC
    import scorecard as SC
    from ik_chess.motion import Skills
    from ik_chess.world import SimWorld
    L = SC.make_layout(arm, board, MC.resolve_set("measured"), SC.NEAR_GAP[(arm, board)], SC.RISER_MM.get((arm, board), 5.5) * 1e-3, "team")
    w = SimWorld(L, seed=1, arm=MC.ARMS[arm], offset_frac=0.0, knight_tidy=True)
    w.setup(chess.Board())
    w.reset_arms()
    mo = Skills(w, 0, log=None)
    kin = w.kins[0]
    x0, y0, yaw = L.robots[0]
    fwd = np.array([-np.sin(np.deg2rad(yaw)), np.cos(np.deg2rad(yaw))])
    q0 = None
    for d, z in ((0.25, 0.12), (0.2, 0.08), (0.2, 0.05), (0.18, 0.08)):           # the stock arm does not reach 0.25 m at 0.12 m height
        p = np.array([kin.pan_xy[0] + d * fwd[0], kin.pan_xy[1] + d * fwd[1], z])
        for sd in ([0.0, 0.2, 0.6, 1.0, 0.0], [0.0, -0.5, 0.3, 1.4, 0.0], [0.0, 0.5, 0.7, 0.5, 0.0]):
            q, e, te, he = kin.solve(p, 0.0, 0.0, np.array(sd), iters=80)
            if e < 1e-3 and te < 1.0:
                q0 = q
                break
        if q0 is not None:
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


def _order(rig, xy, monkeypatch):
    from ik_chess import motion as M
    w, mo, kin, q0, yaw = rig
    monkeypatch.setattr(mo, "q_now", lambda: np.append(q0, 0.3))
    return mo.yaw_order(M.YAWS, xy)


@pytest.mark.parametrize("d_pan", [0.4, -0.4, 0.2])
def test_default_ranking_names_the_keep_the_roll_heading(rig, monkeypatch, d_pan):
    xy, h_true = _target(rig, d_pan)
    order = _order(rig, xy, monkeypatch)
    assert _grid_distance(order[0], h_true) <= np.deg2rad(5.0) + 1e-9, f"top heading {np.degrees(order[0]):.0f} deg, FK says {np.degrees(h_true):.0f} deg"
    dist = [_grid_distance(h, h_true) for h in order]
    assert all(a <= b + 1e-9 for a, b in zip(dist, dist[1:])), "the ranking is not by distance from the FK keep-the-roll heading"


def test_fk_heading_is_roll_minus_pan_on_a_grid(rig):
    """The relation itself, on a 5x5 pan x roll grid, for each arm (yaw_order is shared by the stock and the long arm)."""
    w, mo, kin, q0, yaw = rig
    h0 = kin.tilt_yaw_deg(q0)[1]
    for dp in (-0.5, -0.25, 0.0, 0.25, 0.5):
        for dr in (-0.8, -0.4, 0.0, 0.4, 0.8):
            q = q0.copy()
            q[0] += dp
            q[4] += dr
            want = h0 + dr - dp
            assert _grid_distance(kin.tilt_yaw_deg(q)[1], want) < np.deg2rad(0.5), (dp, dr)
