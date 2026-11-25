"""The holding half of the pad-friction boundary (#260): with friction angle above the collar slope (mu 0.5, arctan 26.6 deg; the rig's rubber bands mu 0.8, 38.7 deg) the
collar-gripped 28 mm pawn stays in the jaws through the lift and the release at IK_NOSLIP=5. The ejecting half (mu 0.3) is test_pad_friction.py, in the fast tier. Slow tier."""
import pytest

from real.tests.test_pad_friction import _e7e5


@pytest.mark.parametrize("mu", [0.5, 0.8])
def test_collar_grasp_holds_when_friction_angle_exceeds_the_slope(mu, monkeypatch):
    monkeypatch.setenv("IK_NOSLIP", "5")
    plan = _e7e5(mu)
    assert plan.ok, plan.why
