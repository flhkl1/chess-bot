"""#300: the long follower's shoulder_lift stays within -55..+75 deg everywhere: its upper soft limit is +75 (the gripper first touches the shoulder bracket's spring-pin hardware at lift 90 / elbow +95, 27 mm clear at 75).
A SOFT limit: it bounds planned and commanded poses (planner, safety limits, teleop clamp), it cannot stop a power-off fall; what would is a mechanical stop (a printed block at lift ~80) or keeping the arm's fall away from the corner
(the forward rest pose does: from the rest a fall cannot reach lift 90). Run from ik_chess/ (about 2 GB; through dibs): python -m pytest tests/test_lift_soft_limit.py -q"""
import json
import sys
from pathlib import Path

import chess
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import arm as A  # noqa: E402
from ik_chess import scene as S  # noqa: E402

LO_DEG, HI_DEG = -55.0, 75.0
TOL = 0.5          # deg: servo tracking error / safety margin
POST_DEG = -57.0   # the model range of the long arm (the spring post); parking poses may sit on it


def test_the_config_constants_and_the_real_config_option():
    assert np.isclose(np.degrees(S.LIFT_PLAN_UPPER_LONG), HI_DEG, atol=0.01) and np.isclose(np.degrees(S.LIFT_PLAN_LIMIT_LONG), LO_DEG, atol=0.01)
    from real.config import Config
    assert Config().shoulder_lift_max_deg is None                         # the stock rig keeps the model's range
    assert Config(shoulder_lift_max_deg=75.0).shoulder_lift_max_deg == 75.0
    ex = json.loads((Path(__file__).resolve().parents[1] / "real" / "ik_real.example.json").read_text())
    assert "shoulder_lift_max_deg" in ex, "document the long-follower value in the example config"


def test_every_rest_candidate_of_the_long_arm_is_inside_the_soft_limits():
    """The rest poses the simulator can use: arm.LONG_REST_Q (when this tree has it) and the centred home of the validated layout (home_center.json). The old sideways imaging poses
    (assets/imaging_poses.json, lift down to -80 deg for robot 1) are no longer used by anything and are not checked."""
    poses = []
    if hasattr(A, "LONG_REST_Q"):
        poses.append(("LONG_REST_Q", A.LONG_REST_Q))
    home = Path(__file__).resolve().parents[1] / "ik_chess" / "assets" / "home_center.json"
    for k, v in json.loads(home.read_text()).items():
        poses.append((f"home_center {k}", np.array(v["q"])))
    assert poses
    for name, q in poses:
        lift = np.degrees(q[1])
        assert LO_DEG - TOL <= lift <= HI_DEG + TOL, f"{name}: lift {lift:.1f} deg outside {LO_DEG}..{HI_DEG}"


@pytest.mark.parametrize("moves", [("e2e4",), ("e2e4", "d7d5", "e4d5")])
def test_every_planned_and_executed_long_arm_pose_stays_inside_the_soft_limits(moves):
    """Executed streams (what the servos are commanded) of a long-arm game start: the lift never leaves -55..+75 deg (including the far captures: the reach that wants the highest lift)."""
    from ik_chess.geometry import layout_for
    from ik_chess.motion import Skills
    from ik_chess.player import Player
    from ik_chess.world import SimWorld
    from simtest import trace as _trace
    lo0, hi0 = A.LO.copy(), A.HI.copy()
    try:
        L = layout_for(0.057, "long", two_robots=True, border=0.025)
        w = SimWorld(L, seed=3, offset_frac=0.02, arm="long", knight_tidy=True)
        w.reset_arms()
        mos = [Skills(w, k, log=lambda *a: None) for k in range(2)]
        pl = Player(w, mos, "oracle")
        b = chess.Board()
        pl.reset(b)
        tr = _trace.attach(w, mos, 0, pl)
        for u in moves:
            mv = chess.Move.from_uci(u)
            r = pl.play(b, mv)
            assert r.ok, (u, r.phase, r.why)
            b.push(mv)
        q = np.array(tr.arrays()["q_cmd"])
        lift = np.degrees(q[:, 1])
        # the streams include the arm's parking pose, which on a tree without the forward rest (#319) sits on the spring post (-57 deg); the powered -55 limit itself is asserted in test_long_arm_lift_limit
        assert lift.min() >= POST_DEG - TOL and lift.max() <= HI_DEG + TOL, f"commanded lift {lift.min():.1f}..{lift.max():.1f} deg outside {POST_DEG}..{HI_DEG}"
    finally:
        A.LO[:], A.HI[:] = lo0, hi0
