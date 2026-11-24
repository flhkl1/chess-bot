"""#170: the planner's believed board pose and tilt are separate from the world's true ones.

The arm of a world whose board plane is tilted by R stands tilted by R about the board centre C: a point the planner commands lands at C + R (p - C) instead of p. Acceptance: truth tilt +3 deg and belief 0
(and the reverse): the planner's targets are off by exactly that geometry while the physics is tilted; the config pair is recorded in full."""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.belief import BeliefWorld, describe_pair, tilt_rotation_xy, with_tilt  # noqa: E402
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402


def _flat():
    return layout_for(0.057, "long", border=0.025, piece_set="fide_c02")


def _tcp_error(L_truth, L_belief, target):
    """Plan to `target` with the belief's kinematics, execute the joint angles on the truth's arm: (where the gripper really is - target, the truth world)."""
    w = SimWorld(L_truth, seed=1, arm="long", offset_frac=0.0)
    wb = BeliefWorld(w, L_belief)
    q, pe, te, ye = wb.kin.solve(np.asarray(target, float), 0.0, 0.0, np.zeros(5) + [0.0, -0.9, 1.2, -0.8, 0.0])
    assert pe < 1e-3, f"the belief arm cannot reach {target}: {pe}"
    p_true = w.kin.fk(q)[0]
    return p_true - np.asarray(wb.kin.fk(q)[0]), w, wb, q


@pytest.mark.parametrize("truth_tilt,belief_tilt", [(3.0, 0.0), (0.0, 3.0), (-2.0, 2.0)])
def test_the_planners_target_is_off_by_the_tilt_geometry(truth_tilt, belief_tilt):
    flat = _flat()
    Lt, Lb = with_tilt(flat, truth_tilt, 0.0), with_tilt(flat, belief_tilt, 0.0)
    target = np.array([flat.center[0], flat.center[1] + 0.05, flat.board_thick + 0.10])
    err, w, wb, q = _tcp_error(Lt, Lb, target)
    Rt, Rb = tilt_rotation_xy(truth_tilt), tilt_rotation_xy(belief_tilt)
    C = np.array(Lt.tilt_center)
    p_b = wb.kin.fk(q)[0]
    expect = (C + Rt @ Rb.T @ (p_b - C)) - p_b            # the belief arm rotated back to flat, then the truth's tilt applied
    assert np.allclose(err, expect, atol=2e-4), (err * 1000, expect * 1000)
    assert abs(truth_tilt - belief_tilt) < 1e-9 or np.linalg.norm(err) > 0.003, "a 3 deg tilt error moves the gripper by millimetres at this reach"
    # the physics world is the truth: gravity and the arm mount carry the truth's tilt, the planner's model the belief's
    assert np.allclose(w.m.opt.gravity, Rt @ np.array([0, 0, -9.81]))
    assert np.allclose(wb.m.opt.gravity, Rb @ np.array([0, 0, -9.81]))


def test_without_an_error_belief_and_truth_agree():
    flat = _flat()
    err, *_ = _tcp_error(with_tilt(flat, 2.0, 0.0), with_tilt(flat, 2.0, 0.0), [flat.center[0], flat.center[1] + 0.05, flat.board_thick + 0.10])
    assert np.linalg.norm(err) < 1e-6


def test_the_planner_reads_the_belief_layout_and_the_physics_the_truth():
    flat = _flat()
    Lb = flat.with_(center=(flat.center[0] + 0.0045, flat.center[1] - 0.003), yaw_deg=flat.yaw_deg + 1.0)
    w = SimWorld(flat, seed=1, arm="long", offset_frac=0.0)
    wb = BeliefWorld(w, Lb)
    mo = Skills(wb, 0)
    assert mo.w.L is Lb and mo.kin is wb.kins[0] and mo.srv is w.servos[0], "planner: belief layout and kinematics; execution: the truth's servo"
    sq = "e4"
    assert np.linalg.norm(np.asarray(mo.w.L.square_xy(sq)) - np.asarray(w.L.square_xy(sq))) > 0.004, "the planner aims at the believed square centre"
    assert wb.d is w.d and wb.names == w.names
    wb.where["x"] = ("hand",)
    assert w.where["x"] == ("hand",), "writes go to the world"


def test_the_pair_is_recorded_in_full():
    flat = _flat()
    Lt, Lb = with_tilt(flat, 3.0, 0.0), flat.with_(center=(flat.center[0] + 0.004, flat.center[1]))
    rec = describe_pair(Lt, Lb)
    assert set(rec) == {"truth", "belief", "error"} and rec["truth"]["tilt_deg"] == pytest.approx(3.0, abs=1e-6) and rec["belief"]["tilt_deg"] == pytest.approx(0.0, abs=1e-6)
    assert rec["error"]["center_mm"][0] == pytest.approx(4.0) and rec["error"]["tilt_deg"] == pytest.approx(-3.0, abs=1e-6)
    assert len(rec["truth"]["scene_tilt"]) == 9


def test_a_belief_with_other_pieces_is_refused():
    flat = _flat()
    w = SimWorld(flat, seed=1, arm="long", offset_frac=0.0)
    with pytest.raises(ValueError):
        BeliefWorld(w, layout_for(0.057, "long", border=0.025, piece_set="uscf_regulation", two_robots=True))
