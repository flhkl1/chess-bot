"""A mocked Feetech bus for testing teleop_long.py without hardware: a leader and a follower that apply LeRobot 0.6.1's DEGREES normalisation to a PHYSICAL joint
angle (degrees from the middle pose, the pose both arms are homed in, raw tick 2048). Formulas copied from lerobot/motors/motors_bus.py (_normalize / _unnormalize) and
the servo's Min/Max_Position_Limit registers (written from range_min/range_max by write_calibration)."""
from __future__ import annotations

import numpy as np

MOTORS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
ARM = MOTORS[:5]
MAX_RES = 4095


def mid(c):
    return 0.5 * (c["range_min"] + c["range_max"])


class MockLeader:
    """get_action() like SOLeader: encoder ticks -> calibrated degrees (arm) / 0-100 (gripper). `physical` = true joint angles in degrees (gripper: 0-100)."""

    def __init__(self, calibration):
        self.cal, self.physical = calibration, {m: 0.0 for m in MOTORS}

    def get_action(self):
        out = {}
        for m in ARM:
            raw = round(2048 + self.physical[m] * 4096 / 360.0)
            out[f"{m}.pos"] = (raw - mid(self.cal[m])) * 360.0 / MAX_RES
        out["gripper.pos"] = self.physical["gripper"]
        return out


class MockFollower:
    """send_action() like SOFollower: calibrated degrees -> goal ticks (int() truncation) -> clamped by the servo's position-limit registers -> physical angle.
    Counts writes to its calibration (teleop_long must never make any) and keeps the command history."""

    def __init__(self, calibration, present=None):
        self.cal, self.calibration_writes, self.sent, self.reads = calibration, 0, [], 0
        self.physical = {m: 0.0 for m in MOTORS} if present is None else dict(present)

    def get_observation(self):
        self.reads += 1
        out = {}
        for m in ARM:
            raw = 2048 + self.physical[m] * 4096 / 360.0
            out[f"{m}.pos"] = (raw - mid(self.cal[m])) * 360.0 / MAX_RES
        out["gripper.pos"] = self.physical["gripper"]
        return out

    def send_action(self, action):
        self.sent.append(dict(action))
        for m in ARM:
            goal = int(action[f"{m}.pos"] * MAX_RES / 360.0 + mid(self.cal[m]))
            goal = min(self.cal[m]["range_max"], max(self.cal[m]["range_min"], goal))     # servo Min/Max_Position_Limit
            self.physical[m] = (goal - 2048) * 360.0 / 4096
        self.physical["gripper"] = action["gripper.pos"]
        return action

    def write_calibration(self, *a, **k):
        self.calibration_writes += 1


def stock_calibration():
    """Kripner's real recorded stock calibration (third_party/vla-chess/arm/so101_follower_calib.json); ranges in ticks."""
    r = {"shoulder_pan": (680, 3401), "shoulder_lift": (877, 3259), "elbow_flex": (844, 3057), "wrist_flex": (888, 3236), "wrist_roll": (0, 4095), "gripper": (2032, 3504)}
    return {m: dict(id=i + 1, drive_mode=0, homing_offset=0, range_min=lo, range_max=hi) for i, (m, (lo, hi)) in enumerate(r.items())}


def long_follower_calibration(post_deg=-60.0):
    """The same arm recorded the way LeRobot's calibrate() would on the LONG follower: shoulder_lift swept only down to the spring post at `post_deg`."""
    c = stock_calibration()
    c["shoulder_lift"]["range_min"] = int(round(2048 + post_deg * 4096 / 360.0))
    return c


def physical_deg_from_model_rad(q):
    """model joint radians (5 arm joints, wrist_roll's midpoint offset removed) -> physical degrees from the middle pose."""
    mid_rad = np.array([0.0, 0.0, 0.0, 0.0, 0.5 * (-2.74385 + 2.84121)])
    return np.degrees(np.asarray(q, float)[..., :5] - mid_rad)
