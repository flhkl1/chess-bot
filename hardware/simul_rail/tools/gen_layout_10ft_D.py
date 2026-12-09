"""Writes hardware/simul_rail/layout_10ft_D.json (the canonical 10 ft option D geometry). Units mm.

Run: python3 hardware/simul_rail/tools/gen_layout_10ft_D.py
The JSON is the source of truth for everything downstream; this script only builds the derived fields
(travel limits, stations, panel tiles, captured-piece slots) so they cannot drift from the inputs. Bump REV and add a
CHANGELOG entry for every change; every result anyone reports must name the rev it ran on.
"""
import json
from pathlib import Path

REV = 1
CHANGELOG = [
    "rev 1 (2026-12-08, geom10, v0 from the build guide + carriage rev 3 numbers): first canonical file. NOT FROZEN; main declares the freeze.",
]

TABLE_X1, TABLE_HALF_Y = 3048.0, 609.6
TOP_Z = 737.0                       # table top above the floor (layout_Bwood, 12 mm top on 725 mm legs): sim z origin of the table surface
TUBE_Y = 41.0
END_STOP = 30.0
# carriage rev 3 (PR #591 tools/carriage_layout.py): trucks 64 long, centres below, platform frame x = 0 at the plank centre
TRUCK_X = [-140.0, 166.2]
TRUCK_LEN = 64.0
PAN_OFFSET = 48.0                   # pan axis minus platform centre (carriage: free in [-32, +49]; 48 = what the reach scans used; NOT measured)
BOARD_MM, SQUARE_MM, BORDER_MM = 508.0, 57.0, 26.0
BOARD_CX = [567.0, 1205.0, 1843.0, 2481.0]
NEAR = 75.0
BOARD_THICK = 20.0                  # assumed (reach10 harness)
STATION_DX = -170.0                 # the user's station rule: pan axis = board centre - 170
SADDLE_X = [100.0 + 400.0 * k for k in range(8)]   # PROVISIONAL placeholder from the table agent's job: off the seams at x = 305 and 2743

SLOT_PITCH = 52.0
SLOT_COLS, SLOT_ROWS = 5, 6          # per end side: 30 slots = 15 per board (what the robot captures: the opponent's non-king pieces)
END_MARGIN = 10.0                    # slot field starts this far from the table end and from the board edge
RAIL_STRIP = 85.0                    # slot field starts this far from the rail line (platform is +-75)
TILE_W, TILE_L, PANEL_GAP = 90.0, 180.0, 5.0


def build():
    c_lo = END_STOP + (-(TRUCK_X[0] - TRUCK_LEN / 2))
    c_hi = TABLE_X1 - END_STOP - (TRUCK_X[1] + TRUCK_LEN / 2)
    boards = []
    for row, sgn, yaw in ((1, -1, -90.0), (2, 1, 90.0)):          # row 1 at y < 0, row 2 at y > 0 (same as layout_Bwood)
        for i, cx in enumerate(BOARD_CX):
            a, b = NEAR, NEAR + BOARD_MM
            boards.append({
                "id": f"R{row}B{i}", "row": row, "index": i, "centre_x": cx, "x_left": cx - BOARD_MM / 2, "x_right": cx + BOARD_MM / 2,
                "y_near": sgn * a, "y_far": sgn * b, "centre_y": sgn * (a + b) / 2, "square_mm": SQUARE_MM, "border_mm": BORDER_MM,
                "thickness_mm": BOARD_THICK, "yaw_deg": yaw, "top_z_above_table": BOARD_THICK,
                "station_pan_x": cx + STATION_DX,
                "station_platform_x": cx + STATION_DX - PAN_OFFSET,
            })
    # ChArUco: 3 gaps per row, one panel (2 tiles end to end along y) centred on the board depth; tile t owns ids 10t..10t+8 (CH)
    panels, tiles = [], []
    t = 0
    for row, sgn, tag in ((2, 1, "N"), (1, -1, "S")):
        for g in range(3):
            gx = (BOARD_CX[g] + BOARD_CX[g + 1]) / 2
            yc = sgn * (NEAR + BOARD_MM / 2)
            for k, name in enumerate("ab"):
                off = (-1 if k == 0 else 1) * (TILE_L + PANEL_GAP) / 2
                tiles.append({"tile": t, "name": f"{tag}{g + 1}{name}", "kind": "gap", "ids": [10 * t, 10 * t + 8], "x": gx, "y": yc + off, "w_x": TILE_W, "l_y": TILE_L})
                t += 1
            panels.append({"name": f"{tag}{g + 1}", "x": gx, "y": yc, "w_x": TILE_W, "l_y": 2 * TILE_L + PANEL_GAP})
    # 4 spares (tiles 12..15 = T1a, T1b, T2a, T2b): one 90 x 180 tile on each end side, beside the slot field, outboard of it
    field_len = SLOT_ROWS * SLOT_PITCH
    spare_y = RAIL_STRIP + field_len + 10 + TILE_L / 2
    xl = (END_MARGIN + (BOARD_CX[0] - BOARD_MM / 2 - END_MARGIN)) / 2          # centre of the end region
    spare_names = [("T1a", "L", 1), ("T1b", "L", -1), ("T2a", "R", 1), ("T2b", "R", -1)]
    for name, side, sgn in spare_names:
        tiles.append({"tile": t, "name": name, "kind": "spare", "ids": [10 * t, 10 * t + 8], "x": xl if side == "L" else TABLE_X1 - xl,
                      "y": sgn * spare_y, "w_x": TILE_W, "l_y": TILE_L})
        t += 1
    # captured-piece slots: end side s (L/R) x sign: 5 cols x 6 rows, rows counted outward from the rail strip.
    # Left end serves boards 0 and 1 of the row, right end boards 2 and 3; the first 3 rows (nearest the rail) go to the board nearer that end...
    region_w = BOARD_CX[0] - BOARD_MM / 2 - 2 * END_MARGIN
    x_first = END_MARGIN + (region_w - SLOT_COLS * SLOT_PITCH) / 2 + SLOT_PITCH / 2
    slots = []
    for row, sgn in ((1, -1), (2, 1)):
        for side in "LR":
            boards_here = (0, 1) if side == "L" else (3, 2)       # first 3 rows -> first board of the tuple (the board nearer the end)
            for r in range(SLOT_ROWS):
                for c in range(SLOT_COLS):
                    xx = x_first + c * SLOT_PITCH
                    x = xx if side == "L" else TABLE_X1 - xx
                    y = sgn * (RAIL_STRIP + SLOT_PITCH / 2 + r * SLOT_PITCH)
                    bi = boards_here[0 if r < SLOT_ROWS // 2 else 1]
                    n = len([s for s in slots if s["board"] == f"R{row}B{bi}"])
                    st = min(max(x + STATION_DX, c_lo + PAN_OFFSET), c_hi + PAN_OFFSET)
                    slots.append({"board": f"R{row}B{bi}", "n": n, "x": round(x, 2), "y": round(y, 2), "z0_above_table": 0.0, "pad_mm": SLOT_PITCH - 8.0, "station_pan_x": round(st, 2)})
    cams = []
    for sgn, row in ((1, 2), (-1, 1)):
        for cx in (-365.0, -215.0):
            cams.append({"name": f"C_row{row}_x{int(cx)}", "row": row, "platform_x": cx, "platform_y": sgn * 75.0, "z_above_table": 700.0, "hfov_deg": 81.0,
                         "image_px": [1920, 1080], "aim": None, "model": "UNKNOWN (user to say; 81 deg along 1920 px is option C's assumption)"})
    return {
        "variant": "10ft-D", "rev": REV, "changelog": CHANGELOG, "status": "DRAFT, NOT FROZEN (main declares the freeze)", "units": "mm",
        "frame": "x along the rail from the table's left end (0..3048); y across, 0 = the rail line (table centre line); row 2 at y > 0 (the +y row, panels N), row 1 at y < 0 (panels S); platform-frame points (platform_*) are relative to the plank centre. World y of the sim = y + world_y_offset_mm (layout_Bwood puts the rail at 609.6).",
        "world_y_offset_mm": TABLE_HALF_Y, "table_top_z_world": TOP_Z,
        "table": {"x0": 0.0, "x1": TABLE_X1, "y0": -TABLE_HALF_Y, "y1": TABLE_HALF_Y, "width": 2 * TABLE_HALF_Y,
                  "note": "4 x 8 OSB sheet plus two 12 in end strips (seams at x = 305 and 2743); top dimensions are parameters of the table agent until the freeze"},
        "rail": {"tubes_y": [-TUBE_Y, TUBE_Y], "tube_x0": 0.0, "tube_x1": TABLE_X1, "tube_od": 23.4, "tube_axis_z_above_table": 30.0,
                 "saddle_x": SADDLE_X, "saddle_len": 40.0, "saddle_seam_clearance_min": 25.0, "seams_x": [305.0, 2743.0],
                 "saddle_note": "PROVISIONAL: 8 per tube at 400 mm pitch from x = 100 (sheet A's 124 puts a saddle across the seam at 305); the table agent owns the final positions",
                 "end_stop_len": END_STOP, "end_stop_x": [END_STOP, TABLE_X1 - END_STOP]},
        "platform": {"plank": {"x0": -225.0, "x1": 225.0, "y0": -75.0, "y1": 75.0, "thickness": 18.3},
                     "top_above_table": 62.0, "truck_x": TRUCK_X, "truck_len": TRUCK_LEN, "truck_half_width_y": 34.0,
                     "arm_base_x": [22.2, 109.2], "pan_axis_offset": PAN_OFFSET, "pan_axis_offset_range_feasible": [-32.0, 49.0],
                     "pan_axis_offset_note": "from carriage rev 3 (free in [-32, +49] by plank length); 48 is what every reach scan used; NOT measured",
                     "keepout_radius_about_pan_axis": 79.6,
                     "mast": {"post_x": -190.0, "post_y": 0.0, "post_size": 25.4, "z0": 62.0, "z1": 697.0, "camera_head": {"x0": -380.0, "x1": -170.0, "y0": -90.0, "y1": 90.0, "z0": 697.0, "z1": 703.0},
                              "pi_box": {"x0": -243.0, "x1": -203.0, "y0": -55.0, "y1": 55.0, "z0": 75.0, "z1": 175.0}},
                     "servo_cradle": {"x0": -92.0, "x1": -32.0, "y0": -24.0, "y1": 14.0}, "belt_y": 0.0, "belt_z_above_table": 35.0,
                     "source": "carriage rev 3 message to geom10, 2026-12-08 (PR #591 hardware/simul_rail/tools/carriage_layout.py)"},
        "travel": {"platform_centre_x": [c_lo, c_hi], "pan_axis_x": [c_lo + PAN_OFFSET, c_hi + PAN_OFFSET], "stroke_mm": c_hi - c_lo,
                   "rule": "platform centre: tube end + 30 mm stop + truck extent (rear truck -172, front +198.2); pan axis = platform centre + pan_axis_offset"},
        "boards": boards, "board_station_dx": STATION_DX,
        "charuco": {"dictionary": "DICT_4X4_250", "tile_w_x": TILE_W, "tile_l_y": TILE_L, "panels": panels, "tiles": tiles},
        "captured_slots": {"pitch": SLOT_PITCH, "per_board": SLOT_COLS * SLOT_ROWS // 2, "slots": slots,
                           "note": "15 per board = what the robot captures (the opponent's non-king pieces; the human keeps the robot's). 30 per board does NOT fit at a usable pitch: see the PR. Candidate: reach NOT yet checked (reach10)."},
        "cameras": cams,
    }


if __name__ == "__main__":
    out = Path(__file__).resolve().parents[1] / "layout_10ft_D.json"
    out.write_text(json.dumps(build(), indent=1) + "\n")
    print("wrote", out)
