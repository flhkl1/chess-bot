"""Board layout around the arm, with the board BORDER as a parameter.

A real board is larger than its 8 x 8 playing area: roll-up vinyl tournament boards (2.25 in squares, 20 in overall) have ~25 mm of border, USCF
tournament boards 20-22 in with 2.25 in squares have 25-51 mm, the DGT wooden e-board (55 mm squares, 540 mm overall) ~50 mm, the DGT Smart Board
(520 mm) ~40 mm. The arm base cannot stand on the border, so the pan axis must be at least
    near_gap = max(85 mm, border + HOUSING_R + MARGIN)   (HOUSING_R = 40 mm: pan housing / base radius, MARGIN = 10 mm; 85 mm so the kings next to the base can be grasped)
from the PLAYING AREA, and the tray and clock centres at least `tray_offset = border + TRAY_GAP` (TRAY_GAP = 35 mm beyond the board edge).
The reach tools (reach.py, options57.py, frontier.py, heat_options.py, collide.py) take these numbers: `python layout.py --border 25` prints them;
`apply(reach_module, border)` sets reach.D_MIN and reach.SIDE_OFFSET.
"""
import argparse

HOUSING_R = 40.0
MARGIN = 10.0
TRAY_GAP = 35.0
BORDERS = {"folding/small": 10.0, "roll-up vinyl 2.25 in squares (20 in board)": 25.4, "DGT Smart Board (520 mm, 55 mm squares)": 40.0,
           "DGT wooden e-board (540 mm, 55 mm squares)": 50.0, "USCF 22 in board, 2.25 in squares": 50.8}


MIN_GAP = 85.0   # IK-sim finding (mesh planner, final long arm): a king next to the base cannot be grasped from 75 mm, 32/32 start-position grasps work from 85 mm


def near_gap(border_mm: float) -> float:
    return max(MIN_GAP, border_mm + HOUSING_R + MARGIN)


def tray_offset(border_mm: float) -> float:
    return border_mm + TRAY_GAP


def apply(reach_module, border_mm: float):
    reach_module.D_MIN = near_gap(border_mm)
    reach_module.SIDE_OFFSET = tray_offset(border_mm)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--border", type=float, default=25.0); a = ap.parse_args()
    print(f"border {a.border:g} mm -> pan axis >= {near_gap(a.border):g} mm from the playing area; tray/clock centres >= {tray_offset(a.border):g} mm from the playing area")
    for k, v in BORDERS.items():
        print(f"  {k}: border {v:g} mm, pan axis >= {near_gap(v):g} mm")
