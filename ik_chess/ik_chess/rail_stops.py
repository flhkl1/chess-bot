"""Legal carriage stops on the simul table (pure geometry, no MuJoCo). NOTE: `Limits.table()` and the prose below are the LEGACY 4x8 (8 ft) table; the 10 ft option D table is `Limits.from_layout()` (layout_10ft_D.json).

Travel (docs/SIMUL_TABLE_BUILD.md, option D): two 92 in (2336.8 mm) tubes lie flush with the 92-1/4 in frame, which is centered on the 96 in (2438.4 mm) top; an end stop (30 mm) sits at each end and
the truck half-length is 107 mm, so the PLATFORM CENTER may travel x in [47.7 + 137, 2390.7 - 137] = [184.7, 2253.7] mm in the table frame (a stroke of 2069 mm, the doc's number). The frame's
centring on the top is an ASSUMPTION to measure at the table (#400): every figure shifts with it.

A board's station is `centre_x + dx` (dx = -170 mm, the user's rule). When that is outside the travel it is CLAMPED to the end stop, and the slide chooser (rail_plan.py) then finds the shortest legal
slide per square. Mirroring it (dx +170) was tried first and is WRONG: the arm faces +x along the rail, so the mirrored station puts most squares behind it (#345 kinematic scans: board 1, row 2: 19/64 reachable at
the -7 deg shoulder floor, 23 at -55; row 1 about 25; clamped to the end stop 45-52/64 at -7). Nothing is clipped silently: the Stop says it was clamped and by how much."""
from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

TABLE_LEN_MM = 2438.4
FRAME_LEN_MM = 92.25 * 25.4
TUBE_LEN_MM = 92.0 * 25.4
END_STOP_MM = 30.0
TRUCK_HALF_MM = 107.0
LAYOUT_10FT = Path(__file__).resolve().parents[2] / "hardware" / "simul_rail" / "layout_10ft_D.json"      # the canonical 10 ft option D geometry (#593); `rev` is the frozen revision


def load_layout(path=None):
    return json.loads(Path(path or LAYOUT_10FT).read_text())


@dataclass(frozen=True)
class Limits:
    lo_mm: float
    hi_mm: float

    @classmethod
    def table(cls, arm_offset_mm=0.0, overhang_mm=0.0):
        """Limits of the PAN AXIS (= the platform center when arm_offset_mm is 0, which is NOT measured: the reach agent finds the pan axis about +48 mm ahead of the platform center, so pass arm_offset_mm=48
        to see the real effect). `overhang_mm`: the tube runs this far past EACH end of the frame (a full 10 ft tube gives 352 mm; 0 = cut flush to 92 in): the travel grows by it at both ends."""
        tube_lo = (TABLE_LEN_MM - FRAME_LEN_MM) / 2.0 + (FRAME_LEN_MM - TUBE_LEN_MM) / 2.0
        lo = tube_lo + END_STOP_MM + TRUCK_HALF_MM
        hi = tube_lo + TUBE_LEN_MM - END_STOP_MM - TRUCK_HALF_MM
        return cls(lo - overhang_mm + arm_offset_mm, hi + overhang_mm + arm_offset_mm)

    @classmethod
    def from_layout(cls, layout=None):
        """Limits of the PAN AXIS (not the platform center) on the 10 ft table, read from layout_10ft_D.json: `travel.commandable_pan_axis_x`, what the carriage DRIVER accepts (home backoff at the near end,
        soft margin at the far end), so no planned station can raise LimitError. Nothing is hard-coded here: a new rev of the file moves the limits. `hard_from_layout` is the stop-to-stop range."""
        lay = layout if isinstance(layout, dict) else load_layout(layout)
        lo, hi = lay["travel"]["commandable_pan_axis_x"]
        return cls(float(lo), float(hi))

    @classmethod
    def hard_from_layout(cls, layout=None):
        """The pan axis between the two END STOPS (`travel.pan_axis_x`), not commandable all the way: see from_layout."""
        lay = layout if isinstance(layout, dict) else load_layout(layout)
        lo, hi = lay["travel"]["pan_axis_x"]
        return cls(float(lo), float(hi))

    def legal(self, x_mm, tol_mm=0.0):
        return self.lo_mm - tol_mm <= x_mm <= self.hi_mm + tol_mm

    def clamp(self, x_mm):
        return min(max(x_mm, self.lo_mm), self.hi_mm)


@dataclass(frozen=True)
class Stop:
    x_mm: float
    clamped: bool
    wanted_mm: float
    reason: str


def station_for(centre_x_mm: float, dx_mm: float, limits: Limits) -> Stop:
    want = centre_x_mm + dx_mm
    if limits.legal(want):
        return Stop(want, False, want, "as wanted")
    x = limits.clamp(want)
    return Stop(x, True, want, f"station {want:.0f} mm is {abs(x - want):.0f} mm beyond travel [{limits.lo_mm:.0f}, {limits.hi_mm:.0f}]: clamped to the end stop; the slide chooser serves what it cannot reach")


def legal_stop(x_mm: float, limits: Limits) -> float:
    """Any commanded stop (a slide target, a graveyard slot) goes through this: never beyond the end stops."""
    return limits.clamp(x_mm)


def board_centres(n=4, board_mm=508.0, gap_mm=130.0, table_mm=TABLE_LEN_MM):
    """Center x of each board in a row of n, centered on the table (8.2 mm spare at each end for 4 x 508 + 3 x 130)."""
    row = n * board_mm + (n - 1) * gap_mm
    x0 = (table_mm - row) / 2.0
    return [x0 + board_mm / 2.0 + i * (board_mm + gap_mm) for i in range(n)]


def board_centres_from_layout(layout=None, row=2):
    """Centre x of the 4 boards of one row, from layout_10ft_D.json (the same list for both rows)."""
    lay = layout if isinstance(layout, dict) else load_layout(layout)
    return [b["centre_x"] for b in sorted(lay["boards"], key=lambda b: b["index"]) if b["row"] == row]
