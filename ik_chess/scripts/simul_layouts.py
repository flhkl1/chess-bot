"""Shared builders of the simul-rail layouts, used by the scripts AND the tests (tests/test_park_everywhere.py): one definition of the stations, clocks and neighbour obstacles.
R (hardware/simul_rail/layout_R_one_row.json): one row of 8, the arm faces +y across the rails, one stop per board; `r_layout(station)` is departure_sweep's board-0 / stop-0 build moved to that board's stop
(station 0 with defaults is byte-for-byte what departure_sweep always built); `rail=True` adds the carriage axis along x, `neighbours=True` the other boards, their start pieces and clocks as static obstacles.
`neighbour_statics` is also what rail_bwood.build uses for the B-wood neighbours."""
import json
from pathlib import Path

import chess
import numpy as np

from ik_chess.geometry import PIECE_SETS, layout_for

ROOT = Path(__file__).resolve().parents[2]
TYP = {chess.KING: "king", chess.QUEEN: "queen", chess.ROOK: "rook", chess.BISHOP: "bishop", chess.KNIGHT: "knight", chess.PAWN: "pawn"}
mm = 0.001
R_FRAME_SHIFT = 0.3852 - 0.3552       # departure_sweep's world frame is the layout json's frame shifted +30 mm in x (board 0 centre 0.3852 vs 355.2 mm)


def neighbour_statics(L2, clock_box):
    """extra_statics tuples for another board `L2` (a Layout with its centre, yaw and board_thick set), its 32 start pieces and its clock box (cx, cy, hx, hy, height)."""
    hw = 4 * L2.square + L2.border
    ex = [("box", L2.center[0], L2.center[1], 0.0, hw, hw, L2.board_thick)]
    for s_, pc in chess.Board().piece_map().items():
        t = TYP[pc.piece_type]
        c = np.asarray(L2.square_xy(chess.square_name(s_)), float)
        ex.append(("cyl", c[0], c[1], L2.board_thick, max(PIECE_SETS[L2.piece_set][t]["r"]) * L2.piece_scale / 1000.0, 0.0, L2.piece_height(t)))
    cx, cy, hx, hy, h = clock_box
    ex.append(("box", cx, cy, 0.0, hx, hy, h))
    return ex


def r_layout(station=0, arm="long", white=True, raise_mm=103.3, rail=False, neighbours=False, piece_set="fide_c02", **layout_kw):
    """Layout R with the robot at board `station`'s stop; extra Layout fields (wrist_geoms, wrist_mass, ...) go in `layout_kw`."""
    J = json.loads((ROOT / "hardware" / "simul_rail" / "layout_R_one_row.json").read_text())
    stops = J["carriage_stops"]
    dx = (stops[station]["x"] - stops[0]["x"]) * mm              # station 0 is departure_sweep's own: all of its constants below are board 0's
    sx, sy = 0.3852 + dx, 0.160

    def board(dxb):
        return layout_for(0.057, arm, border=0.025, robot_white=white, piece_set=piece_set).with_(center=(0.3852 + dxb, 0.488), yaw_deg=(180.0 if white else 0.0), board_thick=0.020)

    L = board(dx).with_(robots=((sx, sy - 0.0388, 0.0),), arm_raise=raise_mm * 1e-3, tray_gap=0.6, clock_center=(0.6632 + dx, 0.3275), clock_yaw_deg=90.0, clock_size=(0.155, 0.060, 0.0833),
                        button_dx=0.0455, button_protrude=0.005, **layout_kw)
    if rail:
        r = J["rails"]
        L = L.with_(rail_axis=(1.0, 0.0, (r["x0"] - stops[station]["x"]) * mm, (r["x1"] - stops[station]["x"]) * mm))
    if neighbours:
        ex = []
        for i, st in enumerate(stops):
            if i != station:
                dxo = (st["x"] - stops[0]["x"]) * mm
                ex += neighbour_statics(board(dxo), (0.6632 + dxo, 0.3275, 0.030, 0.0775, 0.0833))
        L = L.with_(extra_statics=tuple(ex))
    return L
