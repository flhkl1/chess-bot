"""#361: the pad-friction collar grasp over the pawn's start yaw (12 yaws, 0..330 deg in 30 deg steps; about 45 min, so the slow tier). The fast-tier smoke run (test_pad_friction.py) pins yaw 0.

* mu 0.8 (the rig's rubber-band pads, 32 m/s2): the pawn must HOLD at every yaw (rise at least 90% of the TCP lift, tilt under 15 deg). This is the assertion that matters for the real robot. No xfails.
* mu 0.3 (bare printed pads, 8 m/s2): the pawn must be ejected (rise under 10% of the TCP lift), the same criterion as the fast tier. It FAILS at yaws 30, 210 and 300 on main (sweep dibs 7517): strict xfails naming #361, an open
  investigation (the mu 0.3 collar grasp is marginal and yaw dependent: mesh facets or real physics?). At 30 and 210 the pawn is lifted 8.4 mm and topples (tilt 63-65 deg, over the 10% bar); at 300 main's pad holds it the whole
  way (39.8 mm) while the #344 twin-reset code topples it (8.4 mm, tilt 63): it fails the criterion either way, so the xfail covers both.
Run from ik_chess/: IK_NOSLIP=5 python -m pytest real/tests/test_pad_friction_yaws.py"""
import pytest

from real.tests.test_pad_friction import _lift_after_collar_grasp

YAWS = list(range(0, 360, 30))
MU03_FAILS = {30, 120, 210}      # re-derived on the long arm (#434 removed the 50/50 arm these were measured on): 30 and 210 still fail (#361), 120 is new (#465), 300 now ejects as expected


@pytest.fixture(autouse=True)
def _noslip(monkeypatch):
    monkeypatch.setenv("IK_NOSLIP", "5")


@pytest.mark.parametrize("yaw", YAWS)
def test_rubber_band_pads_hold_the_collar_gripped_pawn_at_every_yaw(yaw):
    up, tcp_up, tilt = _lift_after_collar_grasp(0.8, 32.0, yaw)
    assert up >= 0.9 * tcp_up and tilt < 15.0, f"mu 0.8, yaw {yaw}: the pawn rose {1000 * up:.1f} of {1000 * tcp_up:.1f} mm, tilt {tilt:.0f} deg"


@pytest.mark.parametrize("yaw", [pytest.param(y, marks=pytest.mark.xfail(strict=True, reason="#465: on the long arm the mu 0.3 collar grasp holds the pawn at yaw 120 (sibling of #361)" if y == 120 else "#361: mu 0.3 collar grasp at this yaw does not eject the pawn")) if y in MU03_FAILS else y for y in YAWS])
def test_bare_printed_pads_eject_the_collar_gripped_pawn_at_every_yaw(yaw):
    up, tcp_up, _ = _lift_after_collar_grasp(0.3, 8.0, yaw)
    assert up < 0.1 * tcp_up, f"yaw {yaw}: the pawn rose {1000 * up:.1f} mm of {1000 * tcp_up:.1f}: bare printed pads (mu 0.3) should have slipped off the collar"
