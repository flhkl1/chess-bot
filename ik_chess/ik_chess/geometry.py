"""Workspace geometry, all parametrised (metres, world frame: arm base at the origin, +Y toward the board, +Z up).

Nothing in the planner hard-codes a board or piece size: it reads a `Layout`. The defaults are the
measured team board (24.75 cm, 30.9 mm squares) and Kripner's measured piece profiles; override them once
the Amazon set (issue #5) has been measured. The robot plays Black: row 0 (nearest the arm) is rank 8 and
files a..h run from +X (a) to -X (h), the contract of Kripner's stack and of our src/robot.
"""
from __future__ import annotations

from dataclasses import dataclass, field, replace

import numpy as np

# Measured piece profiles (Kripner, pieces.json): height, base radius, mass (kg) and the radius of
# 5 mm slices from the base up. Pawn height 33.9 mm; the knight is approximated by its radial profile.
PROFILES = {
    "king":   dict(h=0.0630, mass=0.0128, r=[10.3, 10.0, 8.5, 7.2, 5.3, 4.4, 9.0, 8.6, 6.3, 8.2, 8.2, 6.3, 5.6]),
    "queen":  dict(h=0.0573, mass=0.0070, r=[12.7, 13.0, 9.8, 10.0, 6.7, 5.2, 4.7, 8.0, 6.6, 9.1, 5.4, 1.9]),
    "rook":   dict(h=0.0383, mass=0.0053, r=[12.0, 11.4, 9.6, 7.0, 6.3, 7.8, 9.6, 9.6]),
    "bishop": dict(h=0.0542, mass=0.0039, r=[10.4, 10.2, 8.6, 4.4, 3.7, 7.0, 7.5, 6.7, 6.3, 2.3, 3.0]),
    "knight": dict(h=0.0474, mass=0.0076, r=[12.5, 12.5, 10.7, 11.9, 13.0, 15.4, 14.8, 10.9, 8.0, 8.1]),
    "pawn":   dict(h=0.0339, mass=0.0022, r=[9.4, 9.0, 6.0, 4.3, 5.9, 5.5, 4.8]),
}
PIECE_NAMES = {"K": "king", "Q": "queen", "R": "rook", "B": "bishop", "N": "knight", "P": "pawn"}


@dataclass(frozen=True)
class Layout:
    center: tuple = (0.0, 0.238)       # board centre (x, y); our board, Kripner's calibration
    yaw_deg: float = 0.0               # board yaw about +Z
    square: float = 0.0309             # measured 30.9 mm
    board_thick: float = 0.0235
    border: float = 0.0235             # slab margin outside the 8x8
    piece_scale: float = 1.0           # scale all piece sizes (e.g. 1.1 for a bigger set)
    # graveyard trays beside the board: (x of the first column, y of the first row), columns step
    # outward (x), rows step in +y.
    tray_pitch: float = 0.033
    tray_cols: int = 3
    tray_rows: int = 6
    tray_x0: float = 0.170
    tray_y0: float = 0.140
    # clock
    clock_center: tuple = (0.200, 0.080)
    clock_size: tuple = (0.100, 0.045, 0.035)   # x, y, z of the body
    button_dx: float = 0.026           # buttons at clock_center.x +- button_dx
    button_travel: float = 0.006

    @property
    def board_top(self) -> float:
        return self.board_thick

    def with_(self, **kw) -> "Layout":
        return replace(self, **kw)

    # ---- squares ----------------------------------------------------------------------------
    def square_xy(self, name: str) -> np.ndarray:
        """World (x, y) of a square centre like 'e4' (on the board plane)."""
        f = ord(name[0]) - ord("a")
        r = int(name[1]) - 1
        col, row = 7 - f, 7 - r
        lx, ly = (col - 3.5) * self.square, (row - 3.5) * self.square
        c, s = np.cos(np.deg2rad(self.yaw_deg)), np.sin(np.deg2rad(self.yaw_deg))
        return np.array([self.center[0] + c * lx - s * ly, self.center[1] + s * lx + c * ly])

    def square_xyz(self, name: str) -> np.ndarray:
        return np.append(self.square_xy(name), self.board_top)

    def square_of_xy(self, xy) -> str | None:
        c, s = np.cos(np.deg2rad(self.yaw_deg)), np.sin(np.deg2rad(self.yaw_deg))
        d = np.asarray(xy[:2]) - np.asarray(self.center)
        lx, ly = c * d[0] + s * d[1], -s * d[0] + c * d[1]
        col, row = int(np.floor(lx / self.square + 4)), int(np.floor(ly / self.square + 4))
        if not (0 <= col < 8 and 0 <= row < 8):
            return None
        return "abcdefgh"[7 - col] + str(8 - row)

    # ---- graveyard ---------------------------------------------------------------------------
    def tray_slot(self, side: int, idx: int) -> np.ndarray:
        """World xyz of graveyard slot `idx` on side 0 (left, -X) or 1 (right, +X).
        Slots fill row by row from the row nearest the arm."""
        row, col = divmod(idx, self.tray_cols)
        if row >= self.tray_rows:
            raise IndexError("graveyard full")
        x = self.tray_x0 + col * self.tray_pitch
        y = self.tray_y0 + row * self.tray_pitch
        return np.array([-x if side == 0 else x, y, self.board_top])

    # ---- clock -------------------------------------------------------------------------------
    def button_xy(self, color_white: bool) -> np.ndarray:
        """Button pressed by the player who just moved (White's button when White moved)."""
        dx = -self.button_dx if color_white else self.button_dx
        return np.array([self.clock_center[0] + dx, self.clock_center[1]])

    @property
    def button_top(self) -> float:
        return self.clock_size[2] + 0.010   # plunger protrudes 10 mm above the body (the jaw plate must not touch the body)


DEFAULT = Layout()


def layout_for(square: float, arm: str = "stock", near_gap: float = 0.070) -> Layout:
    """Board of `square` metres with pieces scaled to match. Extended arm (issue #31 advice): the pan axis is 38.8 mm
    ahead of the arm origin and the board's near edge `near_gap` beyond it: centre y = 0.0388 + near_gap + 4 s.
    The stock layout keeps the measured team placement (centre y = 0.238)."""
    s = square / DEFAULT.square
    if arm == "stock":
        cy = DEFAULT.center[1]
    else:
        cy = 0.0388 + near_gap + 4 * square
    return DEFAULT.with_(square=square, piece_scale=s, center=(0.0, cy), tray_pitch=square * 1.07,
                         tray_x0=4 * square + 0.045 + 0.045 * 0 + 0.012, tray_y0=cy - 4 * square + 0.0,
                         border=0.0235 * s)
