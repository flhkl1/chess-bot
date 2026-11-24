"""The wrist camera + bracket + housing has MASS in the twin (#141 follow-up): the housing solids are density 0 and the gripper has an explicit <inertial>, so before this the sim's wrist torques ignored the camera. The mass is an
ESTIMATE (35 g at the hand-eye camera centre, 49 mm off the roll axis; real/wrist_housing.WRIST_HOUSING_MASS_G) until the real part is weighed.  Run from ik_chess/: python -m pytest real/tests/test_wrist_mass.py -q"""
import json
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
from pathlib import Path

import numpy as np
import pytest

from real.wrist_housing import WRIST_HOUSING_MASS_G, housing_geoms, housing_mass

ROOT = Path(__file__).resolve().parents[3]
HE = ROOT / "calib" / "wrist_hand_eye.json"


def _setup():
    p = ROOT / "calib" / "ik_real.json"
    if not (p.exists() and HE.exists()):
        pytest.skip("the nov21 calibration is not checked out")
    return json.loads(p.read_text())["setup"]["wrist_housing"]


def test_housing_mass_is_the_estimate_at_the_hand_eye_camera_centre_and_overridable():
    spec = _setup()
    m, pos = housing_mass(HE, spec)
    assert m == pytest.approx(WRIST_HOUSING_MASS_G / 1000.0) and 0.030 <= m <= 0.040
    assert np.allclose(np.array(pos) * 1000, [3, 49, -68], atol=1.0), pos            # 49 mm off the roll axis (gripper-frame y)
    assert housing_mass(HE, dict(spec, mass_g=29.0))[0] == pytest.approx(0.029)
    assert housing_mass(HE, None) == () and housing_mass(ROOT / "nope.json", spec) == ()


def _world(with_mass):
    from ik_chess.geometry import layout_for
    from ik_chess.world import SimWorld
    spec = _setup()
    L = layout_for(0.057, "long", border=0.025, robot_white=True, piece_set="fide_c02").with_(wrist_geoms=housing_geoms(HE, spec), wrist_mass=(housing_mass(HE, spec) if with_mass else ()))
    return SimWorld(L, seed=1, arm="long", offset_frac=0.0)


def test_the_end_effector_mass_includes_the_camera_and_its_offset_loads_the_roll_axis():
    import mujoco
    w0, w1 = _world(False), _world(True)
    rb0, rb1 = w0.meta["robots"][0], w1.meta["robots"][0]
    m0, m1 = w0.m, w1.m
    d_mass = float(m1.body_subtreemass[rb1["gbody"]] - m0.body_subtreemass[rb0["gbody"]])
    assert d_mass == pytest.approx(housing_mass(HE, _setup())[0], abs=1e-9), d_mass          # the gripper subtree gained exactly the camera mass
    names = [m1.body(b).name for b in range(m1.nbody)]
    assert any(n.endswith("wristmount_mass") for n in names)
    # the centre of mass of the gripper subtree moved toward the camera side (+y of the gripper frame), off the roll axis
    for w in (w0, w1):
        mujoco.mj_forward(w.m, w.d)
    def com_local(w, rb):
        gb = rb["gbody"]
        R = w.d.xmat[gb].reshape(3, 3)
        return R.T @ (w.d.subtree_com[gb] - w.d.xpos[gb])
    c0, c1 = com_local(w0, rb0), com_local(w1, rb1)
    assert (c1 - c0)[1] > 0.5e-3 or abs((c1 - c0)[1]) > 0.5e-3, (c0, c1)                       # 35 g at 49 mm shifts a ~100 g gripper's COM by several mm in y


def test_a_twin_without_a_housing_has_no_added_mass():
    w0 = _world(False)
    names = [w0.m.body(b).name for b in range(w0.m.nbody)]
    assert not any(n.endswith("wristmount_mass") for n in names)
