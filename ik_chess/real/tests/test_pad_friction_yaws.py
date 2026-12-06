"""#361: the pad-friction collar grasp over the pawn's start yaw (12 yaws, 0..330 deg in 30 deg steps; about 45 min, so the slow tier). The fast-tier smoke run (test_pad_friction.py) pins yaw 0.

* mu 0.8 (the rig's rubber-band pads, 32 m/s2): the pawn must HOLD at every yaw (rise at least 90% of the TCP lift, tilt under 15 deg). This is the assertion that matters for the real robot. No xfails.
* mu 0.3 (bare printed pads, 8 m/s2): the pawn must be ejected (rise under 10% of the TCP lift), the same criterion as the fast tier. History (#361): with the old SOFT jaw contact it FAILED at yaws 30, 210 and 300 (sweep dibs 7517; strict xfails naming #361): at 30 and 210 the pawn was lifted 8.4 mm and toppled (tilt 63-65 deg), at 300 the soft
  pad held it the whole way (39.8 mm) or the #344 twin-reset code toppled it. With the STIFF pad contact of #364 (the default since PR #368) the pawn is ejected at every yaw, so the three xfails XPASSed (strict) in integ's gate a4fdcde4
  and are removed: all twelve yaws are real tests. The soft sink wrapped the pawn at those yaws; rigid pads give the bare-pad friction a clean ejection.
Run from ik_chess/: IK_NOSLIP=5 python -m pytest real/tests/test_pad_friction_yaws.py"""
import pytest

from real.tests.test_pad_friction import _lift_after_collar_grasp

YAWS = list(range(0, 360, 30))


@pytest.fixture(autouse=True)
def _noslip(monkeypatch):
    monkeypatch.setenv("IK_NOSLIP", "5")


@pytest.mark.parametrize("yaw", YAWS)
def test_rubber_band_pads_hold_the_collar_gripped_pawn_at_every_yaw(yaw):
    up, tcp_up, tilt = _lift_after_collar_grasp(0.8, 32.0, yaw)
    assert up >= 0.9 * tcp_up and tilt < 15.0, f"mu 0.8, yaw {yaw}: the pawn rose {1000 * up:.1f} of {1000 * tcp_up:.1f} mm, tilt {tilt:.0f} deg"


@pytest.mark.parametrize("yaw", YAWS)          # yaws 30, 210 and 300 were strict xfails naming #361 on the soft jaw contact; they XPASS with the stiff pads of #364 (integ gate a4fdcde4), so the marks are removed (the xfail lifecycle)
def test_bare_printed_pads_eject_the_collar_gripped_pawn_at_every_yaw(yaw):
    up, tcp_up, _ = _lift_after_collar_grasp(0.3, 8.0, yaw)
    assert up < 0.1 * tcp_up, f"yaw {yaw}: the pawn rose {1000 * up:.1f} mm of {1000 * tcp_up:.1f}: bare printed pads (mu 0.3) should have slipped off the collar"
