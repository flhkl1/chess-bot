"""Centred, retracted between-moves home (IK_HOME=center) and the power-down park pose (issue #113).
The centred pose (pan 0, folded back, wrist curled) is NOT power-off safe at the 57 mm / 25 mm layout: when the servos lose power the arm falls to 3 mm of the board
and does not settle. So torque may only go off at the park pose (the old side pose, power-off safe): Skills.power_down() parks first and refuses to cut torque anywhere else.
Run from ik_chess/ (needs ~3 GB): python -m pytest tests/test_center_home.py -q   (through dibs)"""
import os
import re
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import imaging  # noqa: E402
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Fail, Skills  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402

LO = np.array([-1.91986, -0.995, -1.69, -1.658])
HI = np.array([1.91986, 1.74533, 1.69, 1.658])


def _layout(sq=0.057, border=0.025):
    return layout_for(sq, "long", two_robots=True, border=border)


def test_lookup_is_exact_not_nearest():
    assert imaging.lookup_center(_layout(), "long") is not None
    assert imaging.lookup_center(_layout(0.055), "long") is None            # 55 mm: never silently reuse the 57 mm pose
    assert imaging.lookup_center(_layout(0.057, 0.035), "long") is None
    assert imaging.lookup_center(_layout(0.057), "extended") is None


def test_centred_pose_is_inside_the_joint_limits_with_margin_and_flagged_powered_only():
    e = imaging.lookup_center(_layout(), "long")
    q = np.array(e["q"][:4])
    assert abs(q[0]) < 1e-9                                                  # centred
    assert (np.rad2deg(np.minimum(q - LO, HI - q)) >= 5.0 - 1e-6).all()     # >= 5 deg from every real limit (incl. the spring-post stop on shoulder_lift)
    assert e["powered_only"] is True


@pytest.fixture(scope="module")
def center_world():
    old = os.environ.get("IK_HOME")
    os.environ["IK_HOME"] = "center"
    w = SimWorld(_layout(), seed=3, arm="long")
    w.reset_arms()
    yield w
    if old is None:
        os.environ.pop("IK_HOME")
    else:
        os.environ["IK_HOME"] = old


def test_home_is_centred_and_park_is_the_side_pose(center_world):
    w = center_world
    assert w.home_powered_only
    for k in (0, 1):
        assert abs(w.home_q[k][0]) < 1e-9
        assert abs(abs(w.park_q[k][0]) - 1.91986) < 1e-3                     # the old side pose
    assert not np.allclose(w.home_q[0], w.park_q[0])


def test_default_home_is_the_park_pose():
    """Default IK_HOME=side: the centred home is opt-in (IK_HOME=center) until the knight carry out of b1 is fixed (b1c3 +x touches the c1 bishop from the centred home, issue #113)."""
    old = os.environ.pop("IK_HOME", None)
    try:
        w = SimWorld(_layout(), seed=3, arm="long")
        assert not w.home_powered_only
        for k in (0, 1):
            assert np.allclose(w.home_q[k], w.park_q[k])
    finally:
        if old is not None:
            os.environ["IK_HOME"] = old


def test_center_flag_is_centred_on_the_validated_layout_and_side_elsewhere():
    old = os.environ.get("IK_HOME")
    os.environ["IK_HOME"] = "center"
    try:
        w = SimWorld(_layout(), seed=3, arm="long")
        assert w.home_powered_only and abs(w.home_q[0][0]) < 1e-9
        w2 = SimWorld(_layout(0.055), seed=3, arm="long")            # no validated pose at 55 mm: the old side home
        assert not w2.home_powered_only
        assert np.allclose(w2.home_q[0], w2.park_q[0])
    finally:
        if old is None:
            os.environ.pop("IK_HOME")
        else:
            os.environ["IK_HOME"] = old


def test_power_down_goes_through_the_park_pose(center_world):
    w = center_world
    mo = Skills(w, 0, log=lambda *a: None)
    assert mo.powered
    mo.power_down()
    assert not mo.powered
    assert np.abs(mo.q_now()[:4] - np.asarray(w.park_q[0])[:4]).max() <= Skills.POWER_DOWN_TOL


def test_power_down_refuses_to_cut_torque_away_from_the_park_pose(center_world, monkeypatch):
    w = center_world
    w.reset_arms()                                                           # back in the centred home
    mo = Skills(w, 0, log=lambda *a: None)
    monkeypatch.setattr(Skills, "park", lambda self: None)                   # parking "succeeds" but the arm has not moved
    with pytest.raises(Fail):
        mo.power_down()
    assert mo.powered                                                        # the arm stays powered in the centred home


def test_power_down_is_the_only_torque_off_path():
    root = Path(__file__).resolve().parents[1] / "ik_chess"
    hits = []
    for f in root.glob("*.py"):
        for i, line in enumerate(f.read_text().splitlines(), 1):
            if re.search(r"\bpowered\s*=\s*False", line):
                hits.append((f.name, i))
    assert len(hits) == 1 and hits[0][0] == "motion.py", hits
