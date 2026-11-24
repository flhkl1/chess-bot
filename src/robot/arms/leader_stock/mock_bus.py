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


class MockBus:
    """The part of LeRobot's FeetechMotorsBus that teleop_long.safe_connect uses, with the torque register modelled (#143): `torque_log` records every torque change so a test can see that a held
    pose was never dropped; `fail_enable` = motors whose torque-enable write silently does not take (the 2026-11-21 elbow); `drop_on_limp` = what configure() does to a held arm."""

    def __init__(self, torque=None, present=None):
        self.torque = {m: 0 for m in MOTORS} if torque is None else dict(torque)
        self.present = {m: 2048 for m in MOTORS} if present is None else dict(present)
        self.goal = dict(self.present)
        self.fail_enable, self.torque_log, self.connected, self.disconnects, self.writes = set(), [], False, [], []

    def connect(self): self.connected = True
    def disconnect(self, disable_torque=True):
        self.connected = False; self.disconnects.append(disable_torque)
        if disable_torque:
            for m in self.torque: self._set(m, 0)
    def _set(self, m, v):
        if self.torque[m] != v: self.torque_log.append((m, v))
        self.torque[m] = v
    def sync_read(self, name, motors=None, normalize=True, num_retry=0):
        src = {"Torque_Enable": self.torque, "Present_Position": self.present, "Goal_Position": self.goal}[name]
        return {m: src[m] for m in (motors or MOTORS)}
    def sync_write(self, name, values, normalize=True, num_retry=0):
        assert name == "Goal_Position" and normalize is False
        self.writes.append((name, dict(values))); self.goal.update(values); self.torque_log.append(("goal", None))
    def enable_torque(self, motors=None, num_retry=0):
        for m in (MOTORS if motors is None else ([motors] if isinstance(motors, str) else motors)):
            if m not in self.fail_enable: self._set(m, 1)
    def torque_disabled(self):
        import contextlib
        @contextlib.contextmanager
        def ctx():
            for m in MOTORS: self._set(m, 0)
            yield
            self.enable_torque()
        return ctx()


class MockFollower:
    """send_action() like SOFollower: calibrated degrees -> goal ticks (int() truncation) -> clamped by the servo's position-limit registers -> physical angle.
    Counts writes to its calibration (teleop_long must never make any) and keeps the command history."""

    def __init__(self, calibration, present=None):
        self.cal, self.calibration_writes, self.sent, self.reads = calibration, 0, [], 0
        self.physical = {m: 0.0 for m in MOTORS} if present is None else dict(present)
        self.bus, self.cameras, self.configured, self.is_calibrated = MockBus(), {}, 0, True

    def disconnect(self):                     # like SOFollower.disconnect() built with disable_torque_on_disconnect=False
        self.bus.disconnect(disable_torque=False)

    def configure(self):                      # like SOFollower.configure(): torque off on every servo while the settings are rewritten, then on
        self.configured += 1
        with self.bus.torque_disabled():
            pass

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
