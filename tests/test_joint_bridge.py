"""Joint readings: your arm's LeRobot calibration <-> Kripner's (the checkpoint's units)."""

import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "robot"))
from joint_bridge import MOTORS, JointBridge  # noqa: E402

KRIPNER = {
    "shoulder_pan": {"id": 1, "drive_mode": 0, "homing_offset": -1467, "range_min": 680, "range_max": 3401},
    "shoulder_lift": {"id": 2, "drive_mode": 0, "homing_offset": -1652, "range_min": 877, "range_max": 3259},
    "elbow_flex": {"id": 3, "drive_mode": 0, "homing_offset": 1912, "range_min": 844, "range_max": 3057},
    "wrist_flex": {"id": 4, "drive_mode": 0, "homing_offset": 1242, "range_min": 888, "range_max": 3236},
    "wrist_roll": {"id": 5, "drive_mode": 0, "homing_offset": -1516, "range_min": 0, "range_max": 4095},
    "gripper": {"id": 6, "drive_mode": 0, "homing_offset": 1130, "range_min": 2032, "range_max": 3504},
}


def shifted(calib, motor, d_min, d_max):
    out = {m: dict(c) for m, c in calib.items()}
    out[motor]["range_min"] += d_min
    out[motor]["range_max"] += d_max
    return out


def test_same_calibration_is_identity():
    b = JointBridge(KRIPNER, KRIPNER)
    x = np.array([10.0, -20.0, 30.0, 75.0, -5.0, 40.0])
    np.testing.assert_allclose(b.to_kripner(x), x)
    np.testing.assert_allclose(b.from_kripner(x), x)


def test_arm_joint_shift_follows_range_midpoint():
    # our pan range is 100 ticks higher at both ends: same raw tick reads 100 ticks fewer degrees for us
    ours = shifted(KRIPNER, "shoulder_pan", 100, 100)
    b = JointBridge(ours, KRIPNER)
    x = np.zeros(6)
    x[5] = 50.0
    got = b.to_kripner(x)
    assert got[0] == pytest.approx(100 * 360 / 4095)
    np.testing.assert_allclose(got[1:5], 0.0, atol=1e-12)


def test_gripper_rescales_between_ranges():
    ours = shifted(KRIPNER, "gripper", -32, -4)  # 2000..3500 instead of 2032..3504
    b = JointBridge(ours, KRIPNER)
    x = np.zeros(6)
    x[5] = 0.0  # our fully closed = raw 2000, below Kripner's range_min 2032
    raw = 2000
    assert b.to_kripner(x)[5] == pytest.approx((raw - 2032) / (3504 - 2032) * 100)
    x[5] = 100.0  # raw 3500
    assert b.to_kripner(x)[5] == pytest.approx((3500 - 2032) / (3504 - 2032) * 100)


def test_round_trip():
    ours = shifted(shifted(KRIPNER, "elbow_flex", 37, -12), "gripper", 15, 40)
    b = JointBridge(ours, KRIPNER, residual_deg={"wrist_flex": 1.5})
    x = np.array([3.0, -40.0, 55.0, 80.0, 12.0, 33.0])
    np.testing.assert_allclose(b.from_kripner(b.to_kripner(x)), x, atol=1e-9)


def test_residual_offsets_add_in_kripner_units():
    b = JointBridge(KRIPNER, KRIPNER, residual_deg={"shoulder_lift": -2.0})
    x = np.array([0.0, 10.0, 0.0, 0.0, 0.0, 50.0])
    assert b.to_kripner(x)[1] == pytest.approx(8.0)


def test_drive_mode_one_is_refused():
    ours = {m: dict(c) for m, c in KRIPNER.items()}
    ours["wrist_flex"]["drive_mode"] = 1
    with pytest.raises(ValueError, match="drive_mode"):
        JointBridge(ours, KRIPNER)


def test_lerobot_dict_round_trip():
    b = JointBridge(KRIPNER, KRIPNER)
    obs = {f"{m}.pos": float(i) for i, m in enumerate(MOTORS)} | {"overhead": None}
    arr = b.array_from_lerobot(obs)
    assert list(arr) == [0.0, 1.0, 2.0, 3.0, 4.0, 5.0]
    assert b.lerobot_from_array(arr) == {f"{m}.pos": float(i) for i, m in enumerate(MOTORS)}


def test_matches_lerobots_own_normalization():
    """Same raw ticks through LeRobot's Feetech bus with each calibration == the bridge's conversion."""
    from lerobot.motors import Motor, MotorCalibration, MotorNormMode
    from lerobot.motors.feetech import FeetechMotorsBus

    def bus(calib):
        motors = {m: Motor(i + 1, "sts3215", MotorNormMode.DEGREES) for i, m in enumerate(MOTORS[:5])}
        motors["gripper"] = Motor(6, "sts3215", MotorNormMode.RANGE_0_100)
        cal = {m: MotorCalibration(**{k: c[k] for k in ("id", "drive_mode", "homing_offset", "range_min",
                                                       "range_max")}) for m, c in calib.items()}
        return FeetechMotorsBus(port="/dev/null", motors=motors, calibration=cal)

    ours = shifted(shifted(shifted(KRIPNER, "shoulder_pan", 120, 80), "wrist_flex", -60, -20), "gripper", -32, -4)
    bo, bk = bus(ours), bus(KRIPNER)
    raw = {1: 2100, 2: 1500, 3: 2600, 4: 3000, 5: 2047, 6: 2700}
    from_ours = np.array([bo._normalize(raw)[i] for i in range(1, 7)])
    from_kripner = np.array([bk._normalize(raw)[i] for i in range(1, 7)])
    np.testing.assert_allclose(JointBridge(ours, KRIPNER).to_kripner(from_ours), from_kripner, atol=1e-9)
