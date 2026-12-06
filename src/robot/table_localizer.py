"""The localiser interface the rail logic codes against (agreed with the 'charuco' agent through main; the real one reads the table's ChArUco boards from the platform and wrist cameras).

    TableLocalizer.platform_pose(frames=None) -> PlatformPose   (x_mm, y_mm along / across the rail in the TABLE frame, yaw_rad, cov 3x3 over (x, y, yaw))
    TableLocalizer.board_pose(board_id)       -> 4x4 SE(3), board centre in the table frame

`GroundTruthLocalizer` is the stand-in until the vision one exists: ground truth plus Gaussian noise, an optional dropout and an optional lag, behind the same interface. Nothing here touches hardware."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, Protocol

import numpy as np


class LocalizationError(RuntimeError):
    """The localiser could not give a pose (markers not seen, reprojection too bad)."""


@dataclass(frozen=True)
class PlatformPose:
    x_mm: float
    y_mm: float
    yaw_rad: float
    cov: np.ndarray                      # 3x3 over (x_mm, y_mm, yaw_rad)

    @property
    def sigma_x_mm(self) -> float:
        return float(np.sqrt(self.cov[0, 0]))


class TableLocalizer(Protocol):
    def platform_pose(self, frames=None, plat_z=None, prior=None) -> PlatformPose: ...   # plat_z / prior optional (CharucoTableLocalizer); implementations may ignore them
    def board_pose(self, board_id) -> np.ndarray: ...


class GroundTruthLocalizer:
    """truth() -> (x_mm, y_mm, yaw_rad) of the platform in the table frame. Reports `sigma_*` Gaussian noise and the matching covariance. `fail_next(n)` makes the next n calls raise LocalizationError;
    `outlier_next(mm)` makes the next call report a wrong x (a mis-detected marker) with the normal small covariance, as a real bad pose would."""

    def __init__(self, truth: Callable[[], tuple], boards: dict | None = None, sigma_x_mm=0.3, sigma_y_mm=0.3, sigma_yaw_rad=0.002, seed=0):
        self.truth, self.boards = truth, dict(boards or {})
        self.sig = np.array([sigma_x_mm, sigma_y_mm, sigma_yaw_rad], float)
        self.rng = np.random.default_rng(seed)
        self._fail = 0
        self._outlier: float | None = None
        self.calls = 0

    def fail_next(self, n=1):
        self._fail = int(n)

    def outlier_next(self, mm):
        self._outlier = float(mm)

    def platform_pose(self, frames=None, plat_z=None, prior=None) -> PlatformPose:
        self.calls += 1
        if self._fail > 0:
            self._fail -= 1
            raise LocalizationError("no ChArUco board in view")
        x, y, yaw = (float(v) for v in self.truth())
        n = self.rng.normal(0.0, self.sig)
        if self._outlier is not None:
            n[0] += self._outlier
            self._outlier = None
        return PlatformPose(x + n[0], y + n[1], yaw + n[2], np.diag(self.sig ** 2))

    def board_pose(self, board_id) -> np.ndarray:
        try:
            return np.array(self.boards[board_id], float)
        except KeyError:
            raise LocalizationError(f"unknown board {board_id!r}") from None
