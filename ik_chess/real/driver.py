"""Robot drivers: what the replay talks to. All joint values at this interface are the twin's: 5 arm joints in model
radians + the jaw angle in radians (= MuJoCo qpos of the twin).

  Units        model rad <-> Kripner wire <-> (JointBridge) <-> your LeRobot calibrated degrees / 0..100 gripper
  MockDriver   no hardware: first-order servo lag, optional piece between the jaws (tests, rehearsal)
  LeRobotDriver  the real SO-101 follower. LeRobot is imported lazily and ONLY here; nothing constructs this class
                 unless a real mode was confirmed on the command line."""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from . import paths  # noqa: F401


class Units:
    def __init__(self, ours_calib: dict | None = None, theirs_calib: dict | None = None, residual: dict | None = None,
                 gripper_map: str = "raw"):
        from arm import mapping as J          # Kripner's (model, so101_follower_calib.json)
        from joint_bridge import JointBridge
        self.J = J
        if theirs_calib is None:
            theirs_calib = json.loads(Path(J.CALIB_PATH).read_text())
        self.bridge = JointBridge(ours_calib if ours_calib is not None else theirs_calib, theirs_calib, residual, gripper_map)

    @classmethod
    def from_config(cls, cfg):
        from arm import mapping as J
        theirs = Path(cfg.vla_calib) if cfg.vla_calib else Path(J.CALIB_PATH)
        from robots import lerobot_calibration_file
        ours = lerobot_calibration_file(cfg.robot_id)
        if not ours.exists():
            raise FileNotFoundError(f"{ours} is missing: run lerobot-calibrate for the follower first")
        res = Path(cfg.joint_residual)
        load = lambda p: {k: v for k, v in json.loads(Path(p).read_text()).items() if not k.startswith("_")}  # noqa: E731
        return cls(load(ours), load(theirs), json.loads(res.read_text()) if res.exists() else None, cfg.gripper_map)

    def joint_limits_rad(self):
        """(lo5, hi5) in model radians of the arm's own LeRobot calibration range (what the servos can reach)."""
        # Through the same conversion as the joint readings (from_lerobot), so the joint offsets (residual_deg) shift the
        # limits exactly as they shift the readings: a joint resting on its stop reads as on the limit, not beyond it.
        from joint_bridge import ARM, MAX_RES
        ours = self.bridge.ours
        deg = lambda m, t: (t - (ours[m]["range_min"] + ours[m]["range_max"]) / 2.0) * 360.0 / MAX_RES   # noqa: E731
        obs = lambda key: {**{f"{m}.pos": deg(m, ours[m][key]) for m in ARM}, "gripper.pos": 0.0}         # noqa: E731
        lo, hi = self.from_lerobot(obs("range_min"))[:5], self.from_lerobot(obs("range_max"))[:5]
        return np.minimum(lo, hi), np.maximum(lo, hi)

    def to_lerobot(self, q6) -> dict:
        wire = np.array(self.J.qpos_to_wire(np.asarray(q6, float)))
        return self.bridge.lerobot_from_array(self.bridge.from_kripner(wire))

    def from_lerobot(self, obs: dict) -> np.ndarray:
        wire = self.bridge.to_kripner(self.bridge.array_from_lerobot(obs))
        return np.asarray(self.J.wire_to_qpos(wire), float)


class MockDriver:
    """Deterministic stand-in for the arm. `lag` in (0, 1]: fraction of the error closed per command.
    `piece_jaw`: if set, the jaw cannot close below this angle (a piece between the pads)."""
    real = False

    def __init__(self, q0, lag=0.5, piece_jaw: float | None = None, fail_after: int | None = None):
        self.q = np.asarray(q0, float).copy()
        self.cmd = self.q.copy()
        self.lag, self.piece_jaw, self.fail_after = lag, piece_jaw, fail_after
        self.sent: list[np.ndarray] = []
        self.holds = 0
        self.connected = True
        self.released = 0
        self.stuck = False        # simulate a blocked/disconnected servo: measured never follows

    def read_q(self):
        return self.q.copy()

    def send_q(self, q6):
        q6 = np.asarray(q6, float)
        self.sent.append(q6.copy())
        if self.fail_after is not None and len(self.sent) > self.fail_after:
            self.stuck = True
        self.cmd = q6
        if not self.stuck:
            self.q = self.q + self.lag * (q6 - self.q)
            if self.piece_jaw is not None:
                self.q[5] = max(self.q[5], self.piece_jaw)

    def hold(self):
        self.holds += 1
        self.cmd = self.q.copy()

    def torque_off(self):
        self.released = getattr(self, "released", 0) + 1

    def close(self):
        self.connected = False


class LeRobotDriver:
    real = True

    def __init__(self, cfg, units: Units):
        from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig   # lazy: real hardware only
        self.units = units
        self.robot = SO101Follower(SO101FollowerConfig(port=cfg.port, id=cfg.robot_id, use_degrees=True,
                                                       max_relative_target=cfg.max_relative_target_deg, cameras={},
                                                       disable_torque_on_disconnect=False))   # default True would DROP the arm on every exit
        self.connected = False

    def connect(self):
        self.robot.connect()
        self.connected = True
        self.hold()       # goal = present: no jump when torque comes on

    def _present(self):
        p = self.robot.bus.sync_read("Present_Position")
        return {f"{m}.pos": v for m, v in p.items()}

    def read_q(self):
        return self.units.from_lerobot(self._present())

    def send_q(self, q6):
        self.robot.send_action(self.units.to_lerobot(q6))

    def hold(self):
        self.robot.send_action(self._present())

    def torque_off(self):
        """Free-drive for hand-guided calibration, or the final release. The arm goes limp: support it."""
        self.robot.bus.disable_torque()

    def close(self):
        """Disconnect WITHOUT cutting torque (the arm keeps holding its last goal); use torque_off() to release."""
        if self.connected:
            self.robot.disconnect()
            self.connected = False
