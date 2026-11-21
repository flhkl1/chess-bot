"""Joint readings: your arm's LeRobot calibration <-> Kripner's, which the checkpoint was trained in.

LeRobot turns raw servo ticks into numbers with the arm's calibration file:
    arm joints: degrees = (raw - (range_min + range_max) / 2) * 360 / 4095
    gripper:    0..100  = (raw - range_min) / (range_max - range_min) * 100
The policy reads and writes those numbers as Kripner's arm produced them (third_party/vla-chess/arm/
so101_follower_calib.json). LeRobot's calibration puts raw 2047 at the pose held while calibrating, so
the same physical pose has the same raw ticks on both arms, up to how differently that pose was held.
So the bridge goes through raw ticks: your numbers -> raw -> Kripner's numbers, and back. What is left
(the held pose differing) is `residual_deg`, measured on the arm (README, "Calibrate the arm").
"""

import json
from pathlib import Path

import numpy as np

MOTORS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
ARM = MOTORS[:5]
MAX_RES = 4095  # STS3215: 4096 ticks per turn


def _check(calib, who):
    for m in MOTORS:
        if m not in calib:
            raise KeyError(f"{who} calibration has no '{m}'")
        if calib[m].get("drive_mode", 0) != 0:
            raise ValueError(f"{who} calibration: {m} has drive_mode {calib[m]['drive_mode']}; only 0 is supported")


class JointBridge:
    """Arrays of 6 in MOTORS order: 5 arm joints in degrees, then the gripper in 0..100."""

    def __init__(self, ours: dict, theirs: dict, residual_deg: dict | None = None, gripper_map: str = "raw"):
        """gripper_map: "raw" passes raw ticks through (same physical jaw opening when both arms held the jaw alike
        while calibrating); "percent" maps closed->closed and open->open (0..100 of each arm's own range), for arms
        whose gripper was homed at a different jaw opening but whose range sweep went fully closed to fully open."""
        _check(ours, "your")
        _check(theirs, "Kripner's")
        if gripper_map not in ("raw", "percent"):
            raise ValueError(f"gripper_map must be 'raw' or 'percent', not {gripper_map!r}")
        self.ours, self.theirs, self.gripper_map = ours, theirs, gripper_map
        self.residual = np.array([float((residual_deg or {}).get(m, 0.0)) for m in ARM])

    @classmethod
    def from_files(cls, ours_path, theirs_path, residual_path=None):
        def load(p):
            return {k: v for k, v in json.loads(Path(p).read_text()).items() if not k.startswith("_")}

        residual = json.loads(Path(residual_path).read_text()) if residual_path else None
        return cls(load(ours_path), load(theirs_path), residual)

    @staticmethod
    def _mid(c):
        return (c["range_min"] + c["range_max"]) / 2.0

    def _convert(self, x, src, dst):
        x = np.asarray(x, dtype=np.float64)
        out = np.empty(6)
        for i, m in enumerate(ARM):
            raw = x[i] * MAX_RES / 360.0 + self._mid(src[m])
            out[i] = (raw - self._mid(dst[m])) * 360.0 / MAX_RES
        if self.gripper_map == "percent":
            out[5] = x[5]
            return out
        s, d = src["gripper"], dst["gripper"]
        raw = s["range_min"] + x[5] / 100.0 * (s["range_max"] - s["range_min"])
        out[5] = (raw - d["range_min"]) / (d["range_max"] - d["range_min"]) * 100.0
        return out

    def to_kripner(self, x):
        out = self._convert(x, self.ours, self.theirs)
        out[:5] += self.residual
        return out

    def from_kripner(self, x):
        x = np.array(x, dtype=np.float64)
        x[:5] -= self.residual
        return self._convert(x, self.theirs, self.ours)

    @staticmethod
    def array_from_lerobot(obs: dict) -> np.ndarray:
        return np.array([float(obs[f"{m}.pos"]) for m in MOTORS])

    @staticmethod
    def lerobot_from_array(x) -> dict:
        return {f"{m}.pos": float(v) for m, v in zip(MOTORS, x, strict=True)}
