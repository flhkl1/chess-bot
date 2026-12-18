"""#422: does `Motion.yaw_order` rank the jaw headings by the roll they need with the right sign?
Forward kinematics (exact, both arms, vertical approach): jaw heading = roll - pan_joint + const. And `pan_for(xy)` is the NEGATIVE of the pan joint that points at xy (checked by IK on both arms and both robots).
`yaw_order` used heading = h_now + pan_for - q[0] (= pan + roll + const in joint terms): right only at pan_now = 0, off by 2*pan_now otherwise (46 deg at 0.4 rad). The first fix attempt flipped the pan_for term instead
(wrong the other way); the correct keep-the-roll heading is h_now + q[0] + pan_for(xy). The rig starts with the pan turned 0.4 rad so the old and the right formula differ; the target pan joint comes from IK, not from pan_for. This PR fixes the default ranking.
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
    q0 = q0.copy()
    q0[0] += 0.4                       # start with the pan turned (the old formula only agrees with FK near pan 0)
    return w, mo, kin, q0, yaw


def _target(rig, ang_deg, rng=0.2):
    """(world xy at `ang_deg` off robot-forward, the heading the jaw has if ONLY the pan turns to it (roll kept)). The target pan joint comes from IK, so this does not assume how `pan_for` is signed."""
    w, mo, kin, q0, yaw = rig
    a = np.deg2rad(yaw + ang_deg)
    fwd = np.array([-np.sin(a), np.cos(a)])
    p = np.array([kin.pan_xy[0] + rng * fwd[0], kin.pan_xy[1] + rng * fwd[1], 0.08])
    for sd in (q0, [0.0, 0.2, 0.6, 1.0, 0.0], [0.0, -0.5, 0.3, 1.4, 0.0], [0.0, 0.5, 0.7, 0.5, 0.0], [0.0, 0.0, 1.0, 1.0, 0.0]):
        qt, e, te, he = kin.solve(p, 0.0, 0.0, np.array(sd), iters=80)
        if e < 1e-3 and te < 1.0:
            break
    else:
        pytest.fail("no IK for the target")
    q = q0.copy()
    q[0] = qt[0]
    return p[:2], kin.tilt_yaw_deg(q)[1]


def _grid_distance(a, b):
    return abs((a - b + np.pi) % (2 * np.pi) - np.pi)


def _order(rig, xy, monkeypatch):
    from ik_chess import motion as M
    w, mo, kin, q0, yaw = rig
    monkeypatch.setattr(mo, "q_now", lambda: np.append(q0, 0.3))
    return mo.yaw_order(M.YAWS, xy)


@pytest.mark.parametrize("ang", [-40, -20, 20, 40])
def test_default_ranking_names_the_keep_the_roll_heading(rig, monkeypatch, ang):
    xy, h_true = _target(rig, ang)
    order = _order(rig, xy, monkeypatch)
    assert _grid_distance(order[0], h_true) <= np.deg2rad(5.0) + 1e-9, f"top heading {np.degrees(order[0]):.0f} deg, FK says {np.degrees(h_true):.0f} deg"
    assert all(_grid_distance(h, h_true) <= np.deg2rad(25.0) for h in order[:4]), "the first four are not all near the FK keep-the-roll heading"
    assert _grid_distance(order[-1], h_true) >= np.deg2rad(150.0), "the last heading should be the opposite one"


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


@pytest.mark.parametrize("ang", [-40, -20, 20, 40])
def test_roll_select_ranking_names_the_keep_the_roll_heading(rig, monkeypatch, ang):
    """#422 (IK_ROLL_SELECT=1, default off): with the home pull off, the top heading is the one that keeps the current roll (the same FK relation as the default ranking above)."""
    from ik_chess import motion as M
    monkeypatch.setattr(M, "ROLL_SELECT", True)
    monkeypatch.setattr(M, "ROLL_HOME_W", 0.0)
    xy, h_true = _target(rig, ang)
    order = _order(rig, xy, monkeypatch)
    assert _grid_distance(order[0], h_true) <= np.deg2rad(5.0) + 1e-9, f"top heading {np.degrees(order[0]):.0f} deg, FK says {np.degrees(h_true):.0f} deg"
