"""#454 row 7 (DEC3): the sag model must subtract the spring's passive force. The torque a servo holds at rest is qfrc_bias - qfrc_passive (gravity minus the long arm's shoulder spring), what MuJoCo's own
inverse dynamics returns at zero velocity and acceleration. SagModel used qfrc_bias alone, so on the long arm it over-predicted the shoulder load (the lag gains, the standing sag compensation and the
Present_Load estimate all read it). The stock arm has no passive force: nothing changes there."""
import sys
from pathlib import Path
from types import SimpleNamespace

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402
from real.sag import SagModel  # noqa: E402

Q5 = np.array([0.0, 0.3, 1.0, 0.0, 0.0])           # the shoulder spring is engaged here (it is slack below about -0.3 rad of lift)


def _long_sag():
    L = layout_for(0.057, "long", two_robots=True, border=0.025)
    w = SimWorld(L, seed=3, arm="long")
    w.reset_arms()
    return SagModel(SimpleNamespace(w=w))


def _static_inverse(m, d, sag, q5):
    """Static hold torque by MuJoCo's own inverse dynamics at zero velocity and acceleration, on a COPY of the model with the constraint solver and contacts disabled: in the long-arm world the two robots
    overlap at reset (hundreds of contacts, the 'insufficient arena memory' family, #437), and qfrc_inverse would then include their constraint forces (of order 1e5 N m). Gravity and the spring (passive) stay."""
    import copy
    m2 = copy.copy(m)
    m2.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_CONSTRAINT) | int(mujoco.mjtDisableBit.mjDSBL_CONTACT)
    d2 = mujoco.MjData(m2)
    d2.qpos[:] = d.qpos
    for a, v in zip(sag.rb["qadr"][:5], q5):
        d2.qpos[a] = v
    d2.qvel[:] = 0
    mujoco.mj_forward(m2, d2)
    passive = np.array([d2.qfrc_passive[i] for i in sag.dof])
    d2.qacc[:] = 0                                  # AFTER mj_forward (which fills qacc with the free-fall acceleration)
    mujoco.mj_inverse(m2, d2)
    return np.array([d2.qfrc_inverse[i] for i in sag.dof]), passive


def test_the_model_has_a_real_spring_force_at_this_pose():
    sag = _long_sag()
    _, passive = _static_inverse(sag.m, sag.d, sag, Q5)       # the SAME non-arm joint state as the model under test (sag.d holds the twin's qpos, e.g. the gripper)
    assert abs(passive[1]) > 0.3, f"the shoulder spring contributes only {passive[1]:.2f} N m here: the test pose is not informative"


def test_gravity_torque_equals_the_static_inverse_dynamics_including_the_spring():
    sag = _long_sag()
    ref, _ = _static_inverse(sag.m, sag.d, sag, Q5)       # the SAME non-arm joint state as the model under test (sag.d holds the twin's qpos, e.g. the gripper)
    assert np.allclose(sag.gravity_torque(Q5), ref, atol=1e-6), (sag.gravity_torque(Q5), ref)


def test_the_fit_model_torque_also_subtracts_the_spring():
    sag = _long_sag()
    m, d = sag._fit_model()
    ref, _ = _static_inverse(m, d, sag, Q5)
    assert np.allclose(sag.fit_gravity_torque(Q5), ref, atol=1e-6), (sag.fit_gravity_torque(Q5), ref)
