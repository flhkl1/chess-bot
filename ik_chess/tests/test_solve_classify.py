"""#367: the failure classifier of Kin.solve (ik_chess/solve_classify.py) must be right where it is used as a certificate.
Run from ik_chess/ through dibs (one world, ~1 GB): MUJOCO_GL=osmesa python -m pytest tests/test_solve_classify.py -q"""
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
def kin():
    import matrix_check as MC
    import scorecard as SC
    from ik_chess.world import SimWorld
    L = SC.make_layout("long", "b57", MC.resolve_set("measured"), SC.NEAR_GAP[("long", "b57")], SC.RISER_MM[("long", "b57")] * 1e-3, "team")
    w = SimWorld(L, seed=1, arm=MC.ARMS["long"], offset_frac=0.0, knight_tidy=True)
    w.setup(chess.Board())
    w.reset_arms()
    return w.kins[0]


def test_the_envelope_bound_holds_for_every_sampled_joint_vector(kin):
    from ik_chess import arm as A, solve_classify as S
    env = S.Envelope(kin)
    rng = np.random.default_rng(0)
    P0 = np.array([kin.pan_xy[0], kin.pan_xy[1], env.z_lift])
    worst = 0.0
    for _ in range(3000):
        q = A.LO + (A.HI - A.LO) * rng.uniform(0, 1, 5)
        worst = max(worst, float(np.linalg.norm(kin.fk(q)[0] - P0)))
    assert worst <= env.bound, (worst, env.bound)
    assert not env.beyond(kin.fk(A.LO + (A.HI - A.LO) * 0.5)[0])
    assert env.beyond(np.array([kin.pan_xy[0] + env.bound + 0.05, kin.pan_xy[1], env.z_lift]))


def test_the_closed_form_certificate_finds_the_pose_of_every_reachable_configuration(kin):
    """A target that IS the pose of some joint vector inside the limits must never be called unsolvable (a false 'infeasible' would let a pre-check reject a solvable target)."""
    from ik_chess import arm as A, solve_classify as S
    rng = np.random.default_rng(1)
    miss = 0
    for _ in range(60):
        q = A.LO + (A.HI - A.LO) * rng.uniform(0.1, 0.9, 5)
        p, _R = kin.fk(q)
        tilt, yaw = kin.tilt_yaw_deg(q)
        if S.closed_form_solution(kin, p, yaw, tilt, q + rng.normal(0, 0.2, 5), S.DEFAULT_BAND) is None:
            miss += 1
    assert miss == 0, f"{miss} of 60 reachable poses were not found by the closed form"


def test_classes_of_clearly_unsolvable_targets(kin):
    from ik_chess import arm as A, solve_classify as S
    env = S.Envelope(kin)
    seed = A.HOME_Q[:5]
    far = np.array([kin.pan_xy[0], kin.pan_xy[1] + 1.2, 0.1])
    assert S.classify(kin, env, far, 0.0, 0.0, seed) == "OUT_OF_REACH"
    q = A.LO + (A.HI - A.LO) * 0.5
    p, _ = kin.fk(q)
    tilt, yaw = kin.tilt_yaw_deg(q)
    assert S.classify(kin, env, p, yaw, tilt, seed) == "NOT_CONVERGED"          # a solvable pose is never reported as infeasible
