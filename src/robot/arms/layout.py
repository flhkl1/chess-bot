"""Board layout around the arm, with the board BORDER as a parameter.

A real board is larger than its 8 x 8 playing area: roll-up vinyl tournament boards (2.25 in squares, 20 in overall) have ~25 mm of border, USCF
tournament boards 20-22 in with 2.25 in squares have 25-51 mm, the DGT wooden e-board (55 mm squares, 540 mm overall) ~50 mm, the DGT Smart Board
(520 mm) ~40 mm. The arm base cannot stand on the border, so the pan axis must be at least
    near_gap = max(100 mm, border + HOUSING_R + MARGIN)  (HOUSING_R = 40 mm: pan housing / base radius, MARGIN = 10 mm; 100 mm so the kings next to the base can be
    grasped and the shoulder spring never goes slack under gravity-balance on rank 1), nominal placement `recommended_gap(border)`
from the PLAYING AREA, and the tray and clock centres at least `tray_offset = border + TRAY_GAP` (TRAY_GAP = 35 mm beyond the board edge).
Parked arm vs camera: the arm's resting pose must not hide the board from the overhead camera, which stands behind robot 0 (lens to its right). Rule: if a robot's natural fold is ever
hidden by the camera, put the camera on the side that keeps the fold clear (real robot-vs-robot play can add a second camera); see ik_chess/docs/REST_POSE.md.
The reach tools (reach.py, options57.py, frontier.py, heat_options.py, collide.py) take these numbers: `python layout.py --border 25` prints them;
`apply(reach_module, border)` sets reach.D_MIN and reach.SIDE_OFFSET.
"""
import argparse

HOUSING_R = 40.0
MARGIN = 10.0
TRAY_GAP = 35.0
BORDERS = {"folding/small": 10.0, "roll-up vinyl 2.25 in squares (20 in board)": 25.4, "DGT Smart Board (520 mm, 55 mm squares)": 40.0,
           "DGT wooden e-board (540 mm, 55 mm squares)": 50.0, "USCF 22 in board, 2.25 in squares": 50.8}


MIN_GAP = 100.0  # kings next to the base cannot be grasped from 75 mm (IK mesh planner, 85 mm works); with the shoulder spring (70 mm free length) poses on rank 1 at 70-90 mm have a sign-flipping shoulder torque (structural study #53): 100 mm fixes both


def near_gap(border_mm: float) -> float:
    return max(MIN_GAP, border_mm + HOUSING_R + MARGIN)


def recommended_gap(border_mm: float, square_mm: float = 57.0) -> float:
    """Nominal pan-axis distance to place the base at (from the playing area).
    57 mm-class boards (squares >= 55 mm): 100 mm for borders <= 40 mm, 113 mm for 41-51 mm (the robust window with +-10 mm and +-1 deg is 100-115 mm at 40 mm,
    111-115 mm at 51 mm). Smaller squares (board_sizes study, `src/robot/analysis/board_sizes.py`): the window is wide (100 to 176 mm at 50 mm squares, 330 mm and
    more at 30.9 mm), and a taller king needs a little more room at the near edge (50 mm squares with a 100-105 mm king fail the castling carry at exactly 100 mm),
    so sit at 110 mm (113 mm at borders > 40 mm): 10 mm more margin to the near squares, still 60 mm or more from the far edge of every window."""
    base = 100.0 if border_mm <= 40.0 else 113.0
    return base if square_mm >= 55.0 else max(base, 110.0)


def tray_offset(border_mm: float) -> float:
    return border_mm + TRAY_GAP


def apply(reach_module, border_mm: float):
    reach_module.D_MIN = near_gap(border_mm)
    reach_module.SIDE_OFFSET = tray_offset(border_mm)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--border", type=float, default=25.0); ap.add_argument("--square", type=float, default=57.0); a = ap.parse_args()
    print(f"border {a.border:g} mm -> pan axis >= {near_gap(a.border):g} mm from the playing area; tray/clock centres >= {tray_offset(a.border):g} mm from the playing area; recommended nominal gap for {a.square:g} mm squares: {recommended_gap(a.border, a.square):g} mm")
    for k, v in BORDERS.items():
        print(f"  {k}: border {v:g} mm, pan axis >= {near_gap(v):g} mm")
