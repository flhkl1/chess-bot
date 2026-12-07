"""Robot drivers: what the replay talks to. All joint values at this interface are the twin's: 5 arm joints in model
radians + the jaw angle in radians (= MuJoCo qpos of the twin).

  Units        model rad <-> Kripner wire <-> (JointBridge) <-> your LeRobot calibrated degrees / 0..100 gripper
  MockDriver   no hardware: first-order servo lag, optional piece between the jaws (tests, rehearsal)
  LeRobotDriver  the real SO-101 follower. LeRobot is imported lazily and ONLY here; nothing constructs this class
                 unless a real mode was confirmed on the command line."""
from __future__ import annotations

import json
import time
from pathlib import Path

import numpy as np

from . import paths  # noqa: F401


JOINT_NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]


class Units:
    def __init__(self, ours_calib: dict | None = None, theirs_calib: dict | None = None, residual: dict | None = None,
                 gripper_map: str = "raw", gripper_offset_deg: float = 0.0):
        from arm import mapping as J          # Kripner's (model, so101_follower_calib.json)
        from joint_bridge import JointBridge
        self.J = J
        # model jaw angle = the real reading - this: the same physical jaw width reads this much more open on the real gripper than in the model
        # (2026-12-03, long arm: the bishop pinched at -1.3 deg three times with the twin at -5.1, the queen at -1.4 with the twin at -5.3)
        self.gripper_offset = np.radians(float(gripper_offset_deg))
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
        if "long" in str(cfg.robot_id).lower():      # #407: the default file is the STOCK rig's fit (lift +7.3, elbow +5.9, wrist_flex -6.5 deg): on the long arm it would shift every pose by that much
            from .paths import ROOT
            if res.resolve() == (ROOT / "calib" / "joint_residual_deg.json").resolve():
                raise ValueError(f"robot_id {cfg.robot_id!r} is a LONG follower but joint_residual is the stock rig's default file {res}: set config.joint_residual to the long arm's own file "
                                 f"(from the hover check #8; a file of zeros if you really mean none)")
            if not res.exists():
                raise FileNotFoundError(f"joint_residual {res} (long follower) does not exist: write the long arm's own file (zeros if none)")
        load = lambda p: {k: v for k, v in json.loads(Path(p).read_text()).items() if not k.startswith("_")}  # noqa: E731
        return cls(load(ours), load(theirs), json.loads(res.read_text()) if res.exists() else None, cfg.gripper_map,
                   float(getattr(cfg, "gripper_offset_deg", 0.0)))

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
        q6 = np.array(q6, float)
        if len(q6) > 5:
            q6[5] += getattr(self, "gripper_offset", 0.0)
        wire = np.array(self.J.qpos_to_wire(q6))
        return self.bridge.lerobot_from_array(self.bridge.from_kripner(wire))

    def from_lerobot(self, obs: dict) -> np.ndarray:
        wire = self.bridge.to_kripner(self.bridge.array_from_lerobot(obs))
        q = np.asarray(self.J.wire_to_qpos(wire), float)
        if len(q) > 5:
            q[5] -= getattr(self, "gripper_offset", 0.0)
        return q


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
        self.status = {j: 0 for j in JOINT_NAMES}              # the servos' Status register (0 = no error flag)
        self.torque_limit = {j: 1000 for j in JOINT_NAMES}     # the servos' live Torque_Limit (drops to Protective_Torque when overload protection trips)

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

    def read_load(self):
        return np.zeros(6) if getattr(self, "load", None) is None else np.asarray(self.load, float)

    def read_health(self):
        return {"Status": dict(self.status), "Torque_Limit": dict(self.torque_limit)}

    def read_telemetry(self):
        return {"load": [round(float(v), 1) for v in self.read_load()], "torque": [1] * 6, "status": [int(self.status.get(j, 0)) for j in JOINT_NAMES]}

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
        self.gains = {j: (int(p), int(d)) for j, (p, d) in (getattr(cfg, "servo_gains", None) or {}).items()}
        self.connected = False
        self.pan_b = float(np.radians(getattr(cfg, "pan_backlash_deg", 0.0) or 0.0))   # swivel backlash compensation (0 = off)
        self._pan_dir, self._pan_ref = 0, None

    def _apply_gains(self, limp):
        """cfg.servo_gains {joint: [P, D]} on those servos, read back (2026-12-04: a power cut left the long arm's servos limp; the limp connect's
        configure() wrote LeRobot's P 16 / D 32 back and the elbow could not hold the forearm out on the way to the ready pose: tracking abort,
        as on 12-03 run 200940). Limp: written with the torque off (it was off a moment ago). Holding: the EEPROM unlocked, written, locked again,
        the torque never off. -> {joint: (P, D) read back}."""
        b, out = self.robot.bus, {}
        for j, (p, d) in self.gains.items():
            now = (int(b.read("P_Coefficient", j, normalize=False, num_retry=3)), int(b.read("D_Coefficient", j, normalize=False, num_retry=3)))
            if now != (p, d):
                if limp:
                    with b.torque_disabled([j]):
                        b.write("P_Coefficient", j, p, normalize=False, num_retry=3)
                        b.write("D_Coefficient", j, d, normalize=False, num_retry=3)
                else:
                    b.write("Lock", j, 0, num_retry=3)
                    b.write("P_Coefficient", j, p, normalize=False, num_retry=3)
                    b.write("D_Coefficient", j, d, normalize=False, num_retry=3)
                    b.write("Lock", j, 1, num_retry=3)
                now = (int(b.read("P_Coefficient", j, normalize=False, num_retry=3)), int(b.read("D_Coefficient", j, normalize=False, num_retry=3)))
                print(f"  servo gains {j}: P {now[0]} D {now[1]} (wanted {p} / {d}){'' if now == (p, d) else '  MISMATCH: the write did not take'}")
            out[j] = now
        return out

    def connect(self):
        """LeRobot's connect() turns torque OFF on every servo while it rewrites their settings ("we assume the arm is
        at rest"): an arm holding a pose away from its rest FALLS (2026-11-21: it did, and the falling motors' noise
        garbled the elbow's reply so torque was only partly restored). So: if any servo already has torque on, keep it
        on and skip the rewrite (the settings live in the servos' EEPROM); set every goal to the present position, then
        turn torque on where it is off. A fully limp arm gets LeRobot's configure(), with the goals set first."""
        r = self.robot
        r.bus.connect()
        if not r.is_calibrated:
            r.bus.disconnect(disable_torque=False)
            raise RuntimeError("the servos' calibration does not match the LeRobot calibration file: run lerobot-calibrate")
        on = {m: int(v) for m, v in r.bus.sync_read("Torque_Enable", normalize=False, num_retry=3).items()}
        self.connected = True
        self.hold()       # goal = present before any torque comes on: no jump
        if any(on.values()):
            off = [m for m, v in on.items() if not v]
            if off:
                r.bus.enable_torque(off, num_retry=3)
            self.gains_now = self._apply_gains(limp=False)
        else:
            # the arm is limp, so LeRobot's torque-off/rewrite/torque-on is harmless; its writes are not retried and
            # single packets get lost on this bus (2026-11-21: "no status packet" from the shoulder once), so retry
            for attempt in range(3):
                try:
                    r.configure()
                    break
                except ConnectionError:
                    if attempt == 2:
                        raise
                    time.sleep(0.2)
            self.hold()
            self.gains_now = self._apply_gains(limp=True)
            self.hold()

    def _present(self):
        p = self.robot.bus.sync_read("Present_Position")
        return {f"{m}.pos": v for m, v in p.items()}

    def read_q(self):
        q = self.units.from_lerobot(self._present())
        if self.pan_b and self._pan_dir:              # the arm trails the servo by the play in the last direction of motion
            q = np.array(q, float); q[0] -= self._pan_dir * self.pan_b
        return q

    def send_q(self, q6):
        if self.pan_b:                                # backlash compensation of the swivel: lead the servo by the play
            q6 = np.array(q6, float); x = float(q6[0]); eps = np.radians(0.1)
            if self._pan_ref is None:
                self._pan_ref = x
            elif (self._pan_dir >= 0 and x > self._pan_ref) or (self._pan_dir <= 0 and x < self._pan_ref):
                self._pan_ref = x if self._pan_dir else self._pan_ref
            if x > self._pan_ref + eps and self._pan_dir <= 0:
                self._pan_dir, self._pan_ref = 1, x
            elif x < self._pan_ref - eps and self._pan_dir >= 0:
                self._pan_dir, self._pan_ref = -1, x
            elif self._pan_dir > 0 and x > self._pan_ref or self._pan_dir < 0 and x < self._pan_ref:
                self._pan_ref = x
            q6[0] = x + self._pan_dir * self.pan_b
        self.robot.send_action(self.units.to_lerobot(q6))

    def hold(self):
        self.robot.send_action(self._present())

    def read_load(self):
        """Present_Load (%, signed) of the six servos."""
        v = self.robot.bus.sync_read("Present_Load", normalize=False, num_retry=3)
        return np.array([float(v[m]) / 10.0 for m in JOINT_NAMES])

    def read_health(self):
        """{'Status': {joint: int}, 'Torque_Limit': {joint: int}} read live from every servo (retried: reads can glitch while motors work)."""
        b = self.robot.bus
        return {reg: {m: int(v) for m, v in b.sync_read(reg, normalize=False, num_retry=3).items()} for reg in ("Status", "Torque_Limit")}

    def read_telemetry(self):
        """Read-only: per joint (JOINT_NAMES order) Present_Load (%), Torque_Enable and Status, for the run log (a fault could only be inferred before);
        every 10th call also Present_Temperature (deg C; the elbow is the endurance limit on the long arm: #439, 2026-12-03), kept in last_temp."""
        b = self.robot.bus
        g = lambda reg: [int(b.sync_read(reg, normalize=False, num_retry=1)[m]) for m in JOINT_NAMES]
        out = {"load": [round(v / 10.0, 1) for v in g("Present_Load")], "torque": g("Torque_Enable"), "status": g("Status")}
        self._tel_n = getattr(self, "_tel_n", 0) + 1
        if self._tel_n % 10 == 1:
            try:
                self.last_temp = g("Present_Temperature")
                out["temp"] = self.last_temp
            except Exception:                   # noqa: BLE001  (a missing register must not cost the rest)
                pass
        return out

    def torque_off(self):
        """Free-drive for hand-guided calibration, or the final release. The arm goes limp: support it."""
        self.robot.bus.disable_torque()

    def close(self):
        """Disconnect WITHOUT cutting torque (the arm keeps holding its last goal); use torque_off() to release."""
        if self.connected:
            self.robot.disconnect()
            self.connected = False
