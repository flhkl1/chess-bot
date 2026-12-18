"""USER RULE 2026-11-23: no arm ever rests sideways. Every arm's resting (parking, power-down, between-moves home) pose faces forward -- pan about 0, folded on its stops like the regular SO-101 -- even
where it hides the camera's view of the board. A long arm cannot fold its lift as far as the stock arm (shoulder spring post, lift >= -57 deg): it folds as far as the post allows.
Run from ik_chess/ (about 3 GB; through dibs): python -m pytest tests/test_rest_pose.py -q"""
import json
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import arm as A  # noqa: E402
from ik_chess import scene  # noqa: E402
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402

MAX_PAN_RAD = 0.1          # ~6 deg: forward
ARMS = ["short", "long"]
CALIB = Path(__file__).resolve().parents[2] / "calib"


def test_the_rest_constants_face_forward_and_fit_their_arm():
    for name, q in (("STOCK_REST_Q", A.STOCK_REST_Q), ("LONG_REST_Q", A.LONG_REST_Q)):
        assert abs(q[0]) <= MAX_PAN_RAD, f"{name} pan {np.degrees(q[0]):.0f} deg is sideways"
    assert A.LONG_REST_Q[1] >= scene.LIFT_LIMIT_LONG - 1e-9, "the long arm's rest lift must respect the spring post"
    assert A.STOCK_REST_Q[1] >= -1.74533 - 1e-9


@pytest.mark.parametrize("arm", ARMS)
def test_every_arms_rest_pose_in_a_world_faces_forward(arm):
    L = layout_for(0.057 if arm == "long" else 0.04, arm, two_robots=True, border=0.025)
    w = SimWorld(L, seed=3, arm=arm)
    w.reset_arms()
    lo, hi = scene.JOINT_RANGE["shoulder_lift"]
    for k in range(w.nrob):
        for name, q in (("park_q", w.park_q[k]), ("home_q", w.home_q[k])):
            assert abs(q[0]) <= MAX_PAN_RAD, f"{arm} robot {k} {name} pan {np.degrees(q[0]):.0f} deg is sideways"
            assert lo - 1e-9 <= q[1] <= hi + 1e-9, f"{arm} robot {k} {name} lift {q[1]:.3f} outside this arm's range"
        assert np.allclose(w.park_q[k], w.home_q[k]), "one resting pose: home and park are the same"
        assert abs(w.servos[k].q()[0]) <= MAX_PAN_RAD, "reset_arms did not put the arm in its facing-forward rest"
    assert np.allclose(w.home_q[0], A.HOME_Q)


@pytest.mark.parametrize("arm", ARMS)
def test_the_rest_pose_has_no_self_contact_and_touches_nothing(arm):
    """At the rest pose no robot geom is in contact with anything (itself, the other robot, the board, pieces, floor): a pose that looked fine in joint space can fold the arm into itself."""
    import mujoco
    L = layout_for(0.057 if arm == "long" else 0.04, arm, two_robots=True, border=0.025)
    w = SimWorld(L, seed=3, arm=arm)
    w.reset_arms()
    mujoco.mj_forward(w.m, w.d)
    m, d = w.m, w.d
    robot_bodies = {b for b in range(m.nbody) if (m.body(b).name or "").startswith(("r0_", "r1_"))}
    bad = []
    for i in range(d.ncon):
        c = d.contact[i]
        b1, b2 = int(m.geom_bodyid[c.geom1]), int(m.geom_bodyid[c.geom2])
        if (b1 in robot_bodies or b2 in robot_bodies) and c.dist < 0.0:
            bad.append((m.geom(c.geom1).name or m.body(b1).name, m.geom(c.geom2).name or m.body(b2).name, round(float(c.dist) * 1000, 2)))
    assert not bad, f"{arm}: the rest pose is in contact: {bad[:5]}"


def test_the_real_rig_configs_rest_forward():
    seen = 0
    for f in CALIB.glob("*.json"):
        try:
            d = json.loads(f.read_text())
        except ValueError:
            continue
        if isinstance(d, dict) and d.get("home_q_deg"):
            seen += 1
            assert abs(d["home_q_deg"][0]) <= 15.0, f"{f.name}: home_q_deg pan {d['home_q_deg'][0]} deg is sideways"
    assert seen, "no calib home_q_deg found"


def test_power_down_goes_to_the_forward_rest():
    L = layout_for(0.057, "long", two_robots=True, border=0.025)
    w = SimWorld(L, seed=3, arm="long")
    w.reset_arms()
    mo = Skills(w, 0, log=lambda *a: None)
    mo.power_down()
    assert not mo.powered
    assert np.abs(mo.q_now()[:4] - np.asarray(w.park_q[0])[:4]).max() <= Skills.POWER_DOWN_TOL
    assert abs(mo.q_now()[0]) <= MAX_PAN_RAD


def test_the_long_rigs_forward_park_is_clear_and_matches_the_rig_twins_config():
    """#618: the real long-arm rig's park (calib/ik_real_long.json home_q_deg) faces forward, the rig twins' RIG constant mirrors it, and the parked arm keeps at least 10 mm to every piece, the board, the trays and
    its own links (its measured clearance in the 42 mm rig twin is 22 mm; the sideways pan-60 park had 50 mm). The twin also plans the leave-home from it."""
    import chess
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from real.tests.test_place_top_545 import RIG, make_twin
    cfg = json.loads((CALIB / "ik_real_long.json").read_text())["home_q_deg"]
    assert abs(cfg[0]) <= 15.0
    assert np.allclose(cfg, RIG["home_q_deg"]), "the rig twins' RIG home_q_deg must mirror calib/ik_real_long.json"
    tw = make_twin()
    q = np.array(tw.w.home_q[0], float)
    assert abs(q[0]) <= MAX_PAN_RAD
    clr = tw.mo.cl.min_dist(q)
    assert clr >= 0.010, f"the parked arm is only {clr * 1000:.1f} mm from something"
    lh = tw.plan_leave_home(q, chess.Board(None))
    assert lh.ok, lh.why
