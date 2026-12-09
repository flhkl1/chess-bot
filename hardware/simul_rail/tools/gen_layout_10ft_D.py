"""Writes hardware/simul_rail/layout_10ft_D.json (the canonical 10 ft option D geometry). Units mm.

Run: python3 hardware/simul_rail/tools/gen_layout_10ft_D.py
The JSON is the source of truth for everything downstream; this script only builds the derived fields
(travel limits, stations, panel tiles, captured-piece slots) so they cannot drift from the inputs. Bump REV and add a
CHANGELOG entry for every change; every result anyone reports must name the rev it ran on.
"""
import json
import math
from pathlib import Path

REV = 10
CHANGELOG = [
    "rev 10 (2026-12-08, geom10; carriage rev 5d via main): 5 V converter on the post's rear face as COLLISION boxes (mast.dc_converter): DDR-60G-5 envelope (plate + rail + converter, x -268.1..-202.7, y +-46, z 195..285) and the RSD-60G-5 (Pi 5) alternative (x -234.7..-202.7, y +-64, z 210..270); both are in carriage_boxes so reach10's executed runs check the arm's clearance to them; the Pi box was already there. No other change.",
    "rev 9 (2026-12-08, geom10; main): `camera_assumption.reading_rule` written down (the board is READ only at its reading station with the arm at the stock rest; slide stations are for reaching, not reading; cameras unchanged; re-run if the real FOV is narrower than 81 deg) and `travel.driver_stroke_mm` 2605.8 with its reason (travel stroke 2615.8 minus the driver's 10 mm home backoff; the travel itself did NOT change since rev 5). No geometry change.",
    "rev 8 (2026-12-08, geom10): plank width 152.4 (6 in rip, matches the cut list; y +-76.2, was 150; nothing in the platform used the 150, reach numbers unchanged); saddle_note corrected (saddles are 124 + 400k, 160.8 mm from the nearest seam); camera optics named in `camera_assumption` (81 deg horizontal over 1920 px, UNCONFIRMED until the user names the camera models, #400 H); parked-arm occlusion results are in the PR comments (arm at the stock rest). No reach, station or slot number changes.",
    "rev 7 (2026-12-08, geom10): option R block corrected by carriage (belt z 12, range 10.5..13.7; anchor post z follows; three failed part checks recorded; still adopted = false). No other change.",
    "rev 6 (2026-12-08, geom10): FREEZE CANDIDATE content: ALL 8 BOARDS SLIDE +19 mm in x (centres 586/1224/1862/2500; end margins 332 left, 294 right) so the +-105 deg slot wedge still holds 34 slots per left end side; pan limit +-105 deg in ONE constant (platform.pan_limit_deg; slot wedge tan 15 deg, left-end slots re-laid), table_top_z_world 760.4 (table agent: 29-1/2 in legs + 7/16 in OSB), idler spacers (one M5 insert each), servo cradle holes (3 x M4), rear truck towers (carriage rev 5).",
    "rev 5 (2026-12-08, geom10): carriage item H: bigger printed Pi box (x -258.7..-202.7, y +-63, z 75..181), servo 45.4 x 24.8 x 39.6, front truck towers (9 mm above the plank, x 204..268, |y| 24..58), belt anchor posts on the end joist (x 15 and 3033, 26 x 30 footprint, z 0..44), and the recessed-servo OPTION R recorded (not adopted; reach10 compares).",
    "rev 4 (2026-12-08, geom10): left-end slots re-laid inside the wedge the +-110 deg pan range can serve from the pan minimum (reach10 executed smoke: a slot may lie at most 0.364 x its lateral offset behind the pan axis); left spare tiles T1a, T1b moved into the void beside the rail strip (x 55, y +-175, portrait).",
    "rev 3 (2026-12-08, geom10): FRONT-DRIVE platform (carriage rev 5; main: working design): servo cradle, pulley and idlers ahead of the base, plank 525 x 150 (x -227..298), trucks at -72.2 and +236.0, belt anchors at table x 15 and 3033; travel platform centre 134.2..2750.0, pan axis 182.2..2798.0 (board 0 corner reachable kinematically; board 3 needs only 2371). Slot stations follow the new travel.",
    "rev 2 (2026-12-08, geom10): carriage rev 4 numbers: the arm faces +x with the pan axis at platform x +48, so the front truck moves 166.2 -> 127.8 (travel: platform centre 202..2858.2, pan axis 250..2906.2), base footprint x -13.2..73.8; saddles 124 + 400k (table agent, symmetric, 160 mm off both seams); slot pitch 54.8 (widest base 42.8 + 12, as graveyard_slots_Bwood); 17 slots per board = 2 spare queens (n = 0 the robot's colour, 1 the other colour: the rig tray convention, Layout.spare_slot, first_free_slot = 2) + 15 captures; 5 x 7 slots per end side; spare ChArUco tiles turned 90 degrees (180 along x) above the slot field.",
    "rev 1 (2026-12-08, geom10, v0 from the build guide + carriage rev 3 numbers): first canonical file. NOT FROZEN; main declares the freeze.",
]

TABLE_X1, TABLE_HALF_Y = 3048.0, 609.6
TOP_Z = 760.4                       # table top above the floor (layout_Bwood, 12 mm top on 725 mm legs): sim z origin of the table surface
TUBE_Y = 41.0
END_STOP = 30.0
# carriage rev 3 (PR #591 tools/carriage_layout.py): trucks 64 long, centres below, platform frame x = 0 at the plank centre
TRUCK_X = [-72.2, 236.0]
TRUCK_LEN = 64.0
PAN_OFFSET = 48.0                   # pan axis minus platform centre (carriage: free in [-32, +49]; 48 = what the reach scans used; NOT measured)
BOARD_MM, SQUARE_MM, BORDER_MM = 508.0, 57.0, 26.0
BOARD_SHIFT_X = 19.0                # all 8 boards slide +x together (rev 6): the left end margin 313 -> 332 gives the +-105 deg wedge 35 slots per side; the right margin 294 still holds 5 columns. Also widens board 0's corner window by 19 mm
BOARD_CX = [567.0 + BOARD_SHIFT_X, 1205.0 + BOARD_SHIFT_X, 1843.0 + BOARD_SHIFT_X, 2481.0 + BOARD_SHIFT_X]
NEAR = 75.0
BOARD_THICK = 20.0                  # assumed (reach10 harness)
STATION_DX = -170.0                 # the user's station rule: pan axis = board centre - 170
SADDLE_X = [124.0 + 400.0 * k for k in range(8)]   # table agent, 2026-12-08: symmetric about 1524, 160.8 mm from the seams at 305 and 2743

SLOT_PITCH = 54.8                    # widest base 42.8 (fide_c02) + 12 mm for the fingers, as graveyard_slots_Bwood.json
SLOT_COLS, SLOT_ROWS = 5, 7          # per end side: 35 slots; 2 boards x 17 (2 spare queens + 15 captures: the robot takes only the opponent's non-king pieces) = 34, 1 free
PER_BOARD = 17
PAN_LIMIT_DEG = 105.0               # the ONE named pan limit: +-105 deg = 110 minus a 5 deg margin, as reach10's executed runs use (main 12-08; the real range is unconfirmed, #400 D). The slot wedge and its test read it from the file (platform.pan_limit_deg)
WEDGE_MARGIN = 15.0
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
    # 4 spares (tiles 12..15 = T1a, T1b, T2a, T2b): one tile on each end side (turned, 180 along x), beyond the slot field
    field_len = SLOT_ROWS * SLOT_PITCH
    spare_y = RAIL_STRIP + field_len + 10 + TILE_W / 2
    xl = (END_MARGIN + (BOARD_CX[0] - BOARD_MM / 2 - END_MARGIN)) / 2          # centre of the end region
    spare_names = [("T1a", "L", 1), ("T1b", "L", -1), ("T2a", "R", 1), ("T2b", "R", -1)]
    for name, side, sgn in spare_names:
        if side == "L":                         # the wedge void beside the rail strip that no left-end slot can use (see the slots below): 90 wide in x, 180 along y
            tiles.append({"tile": t, "name": name, "kind": "spare", "ids": [10 * t, 10 * t + 8], "x": 55.0, "y": sgn * (RAIL_STRIP + TILE_L / 2), "w_x": TILE_W, "l_y": TILE_L})
        else:
            tiles.append({"tile": t, "name": name, "kind": "spare", "ids": [10 * t, 10 * t + 8], "x": TABLE_X1 - xl, "y": sgn * spare_y, "w_x": TILE_L, "l_y": TILE_W})      # turned: 180 along x
        t += 1
    # captured-piece slots, 2 boards per end side, row-major outward from the rail strip, PER_BOARD each.
    # RIGHT end (in front of the arm): SLOT_COLS x SLOT_ROWS grid. LEFT end (behind the arm at the low stop): only slots the pan range can serve from the pan minimum:
    # pan range +-110 deg means a slot may lie at most tan(20 deg) x its lateral offset behind the pan axis (reach10's executed smoke, 12-08), so x >= pan_min - 0.364 |y| + WEDGE_MARGIN.
    region_w = BOARD_CX[0] - BOARD_MM / 2 - 2 * END_MARGIN
    x_first = END_MARGIN + (region_w - SLOT_COLS * SLOT_PITCH) / 2 + SLOT_PITCH / 2
    pan_min = c_lo + PAN_OFFSET
    slots = []
    for row, sgn in ((1, -1), (2, 1)):
        for side in "LR":
            boards_here = (0, 1) if side == "L" else (3, 2)       # the board nearer that end takes the first PER_BOARD slots
            cand = []
            x_inner = BOARD_CX[0] - BOARD_MM / 2 - END_MARGIN - SLOT_PITCH / 2          # centre of the column next to board 0
            for r in range(9 if side == "L" else SLOT_ROWS):
                y = sgn * (RAIL_STRIP + SLOT_PITCH / 2 + r * SLOT_PITCH)
                rowc = []
                for c in range(SLOT_COLS + 1):
                    x = (x_inner - c * SLOT_PITCH) if side == "L" else TABLE_X1 - (END_MARGIN + SLOT_PITCH / 2 + c * SLOT_PITCH)
                    if c >= SLOT_COLS and side == "R":
                        break
                    if side == "L":
                        if x < END_MARGIN + SLOT_PITCH / 2 - 1e-6:
                            continue
                        if x < pan_min - math.tan(math.radians(PAN_LIMIT_DEG - 90.0)) * abs(y) + WEDGE_MARGIN:
                            continue
                        if x - SLOT_PITCH / 2 < 55.0 + TILE_W / 2 and abs(y) - SLOT_PITCH / 2 < RAIL_STRIP + TILE_L:
                            continue             # the spare tile T1a / T1b sits here
                    rowc.append((x, y))
                cand += sorted(rowc)
            assert len(cand) >= 2 * PER_BOARD, (side, len(cand))
            for k, (x, y) in enumerate(cand[: 2 * PER_BOARD]):
                bi = boards_here[k // PER_BOARD]
                st = min(max(x + STATION_DX, c_lo + PAN_OFFSET), c_hi + PAN_OFFSET)
                slots.append({"board": f"R{row}B{bi}", "n": k % PER_BOARD, "x": round(x, 2), "y": round(y, 2), "z0_above_table": 0.0, "pad_mm": SLOT_PITCH - 12.0, "station_pan_x": round(st, 2)})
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
                 "saddle_note": "PROVISIONAL: 8 per tube at 400 mm pitch from x = 124 (sheet A), so saddles sit at 124 + 400k: no saddle across a seam (nearest seam 160.8 mm away); the table agent owns the final positions",
                 "end_stop_len": END_STOP, "end_stop_x": [END_STOP, TABLE_X1 - END_STOP]},
        "platform": {"plank": {"x0": -227.0, "x1": 298.0, "y0": -76.2, "y1": 76.2, "thickness": 18.3},
                     "top_above_table": 62.0, "truck_x": TRUCK_X, "truck_len": TRUCK_LEN, "truck_half_width_y": 34.0,
                     "arm_base_x": [-13.2, 73.8], "arm_base_y": [-55.3, 55.3], "arm_base_frame": {"x": [-18.5, 79.1], "y": [-60.6, 60.6]}, "arm_facing": "+x (pan 0 points along +x; carriage rev 4, from so101_long.xml)",
                     "lugs": {"front": {"x": 78.8, "y": [-40.0, 40.0]}, "rear": {"x": -23.2, "y": [-35.0, 35.0]}, "boss_radius": 9.0}, "pan_axis_offset": PAN_OFFSET, "pan_axis_offset_range_feasible": [-32.0, 49.0],
                     "pan_axis_offset_note": "from carriage rev 3 (free in [-32, +49] by plank length); 48 is what every reach scan used; NOT measured",
                     "keepout_radius_about_pan_axis": 79.6, "pan_limit_deg": PAN_LIMIT_DEG,
                     "rear_truck_towers": {"x": [TRUCK_X[0] - TRUCK_LEN / 2, TRUCK_X[0] + TRUCK_LEN / 2], "abs_y": [24.0, 58.0], "height_above_plank": 9.0, "slot_x": [-105.2, -39.2], "source": "carriage rev 5: truck centre -72.2 +- 32, tower y +-17 about the tube axis"},
                     "idler_hangers": {"inserts": [[126.0, 8.0], [190.0, 8.0]], "bolt": "M5 x 30 up into a flanged M5 insert in the plank underside, one per idler (no fork)", "idler": "20T GT2 smooth, OD 16, flange 18, 11 high", "idler_z_below_plank_underside": [-14.7, -3.7], "spacer": {"od": 7.6, "id": 5.4, "length": 3.7, "flange_od": 12.0, "qty": 4}, "source": "hardware/simul_rail/manual/rev3_parts.py (PR #591)"}, "tower_slots": {"rear": [-105.2, -39.2], "front": [203.0, 269.0], "width_y": [38.0, 44.0]},
                     "mast": {"post_x": -190.0, "post_y": 0.0, "post_size": 25.4, "z0": 62.0, "z1": 697.0, "camera_head": {"x0": -380.0, "x1": -170.0, "y0": -90.0, "y1": 90.0, "z0": 697.0, "z1": 703.0},
                              "pi_box": {"x0": -258.7, "x1": -202.7, "y0": -63.0, "y1": 63.0, "z0": 75.0, "z1": 181.0},
                              "dc_converter": {"source": "carriage rev 5d (hardware/simul_rail/manual/rev3_parts.py, #591 6eacf0dd): printed plate 92 x 60 x 7 on the post rear face at z 210..270, printed DIN rail on it, converter on the rail; envelope = plate + rail + converter, widest case; z 195..285 for the DDR",
                                              "ddr_60g_5": {"x0": -268.1, "x1": -202.7, "y0": -46.0, "y1": 46.0, "z0": 195.0, "z1": 285.0, "used_with": "Pi 4"},
                                              "rsd_60g_5": {"x0": -234.7, "x1": -202.7, "y0": -64.0, "y1": 64.0, "z0": 210.0, "z1": 270.0, "used_with": "Pi 5 (128 x 60 x 25 on the plate: 128 across y, 60 high, 25 + 7 deep)"}}},
                     "front_truck_towers": {"x": [204.0, 268.0], "abs_y": [24.0, 58.0], "height_above_plank": 9.0},
                     "belt_anchor_posts": {"x_centres": [15.0, 3033.0], "y": 0.0, "footprint": [26.0, 30.0], "y_half": 15.0, "z": [0.0, 44.0], "on": "end joist between the tubes"},
                     "option_R_recessed_servo": {"adopted": False, "plank_pocket": {"x": [122.8, 168.2], "y": [-17.5, 7.3]}, "no_box_above_plank": True, "pulley_axis": [158.0, -5.1], "belt_z_above_table": 12.0, "belt_z_range": [10.5, 13.7], "idlers_hung_lower": True, "anchor_post_z": 12.0, "fails_part_checks": ["anchor post: no room for a screw row under the belt on the 8 mm base", "idler hangers: 24 mm sleeves, single M5 overstressed", "idler A: insert 0.7 mm from the pocket, must move to x 106.8 or less"], "belt_clearances_mm": {"table_top": 9.0, "saddles": 33.8, "tubes": 28.6, "end_stops": 15.3, "trucks": 8.2}, "source": "carriage item H, 2026-12-08"},
                     "servo_cradle": {"x0": 128.0, "x1": 188.0, "y0": -24.0, "y1": 14.0, "height_above_plank_max": 40.0, "servo_size": [45.4, 24.8, 39.6], "holes": {"m4_clearance_mm": 4.5, "counterbore": [8.5, 3.0], "positions": [[134.0, -24.6], [182.0, -24.6], [158.0, 14.4]], "into": "owned M4 x 10 inserts in the plank", "pocket": "PLACEHOLDER until the servo is measured (#400)"}, "servo_axis": [158.0, -5.1], "note": "IN FRONT of the base, outside the keep-out by 0.4 mm: reach10 to collision-check the arm sweeping over x 128..188, y -24..14, z 62..102"},
                     "pulley": {"axis": [158.0, -5.1], "flange_radius": 21.0}, "idlers": [{"x": 126.0, "y": 8.0, "r": 8.0}, {"x": 190.0, "y": 8.0, "r": 8.0}], "belt_anchor_x": [15.0, 3033.0], "belt_y": 0.0, "belt_z_above_table": 35.0,
                     "source": "carriage rev 3 message to geom10, 2026-12-08 (PR #591 hardware/simul_rail/tools/carriage_layout.py)"},
        "travel": {"platform_centre_x": [c_lo, c_hi], "pan_axis_x": [c_lo + PAN_OFFSET, c_hi + PAN_OFFSET], "stroke_mm": c_hi - c_lo, "driver_stroke_mm": c_hi - c_lo - 10.0,
                   "driver_stroke_note": "src/robot/carriage_driver.py CarriageConfig.for_layout: homing stalls at the c_lo stop, backs off home_backoff_mm (10) and defines x = 0 there, so the far stop is at x = stroke_mm = 2615.8 - 10 = 2605.8. This is the home backoff, NOT the soft margins (soft_margin_mm 20 only shortens the far soft limit to 2585.8). The platform-centre travel 134.2..2750.0 (stroke 2615.8) is unchanged since rev 5.",
                   "rule": "platform centre: tube end + 30 mm stop + truck extent (rear truck -104.2, front +268.0); pan axis = platform centre + pan_axis_offset"},
        "boards": boards, "board_station_dx": STATION_DX, "board_shift_x": BOARD_SHIFT_X, "board_base_centres_x": [567.0, 1205.0, 1843.0, 2481.0],
        "charuco": {"dictionary": "DICT_4X4_250", "tile_w_x": TILE_W, "tile_l_y": TILE_L, "panels": panels, "tiles": tiles},
        "captured_slots": {"pitch": SLOT_PITCH, "per_board": PER_BOARD, "spare_queens": 2, "captures_per_board": PER_BOARD - 2, "order": "n = 0 the robot's own-colour spare queen, n = 1 the other colour's (Layout.spare_slot), n >= 2 captures in order", "slots": slots,
                           "note": "15 captures + 2 spare queens per board (the robot takes only the opponent's non-king pieces; main 12-08: 15 is right). 30 captures per board do NOT fit: see PR #594. Candidate: reach NOT yet checked (reach10)."},
        "camera_assumption": {"hfov_deg": 81.0, "image_px": [1920, 1080], "reading_rule": "The board is READ (all 64 squares and piece tops) only at its reading station (platform x = station_platform_x) with the arm parked at the stock SO-101 rest; at that position both cameras of the row see every square and piece top (parked-arm occlusion run, rev 8). Slide stations are for reaching, not for reading. Camera positions stay as listed. If the real FOV (#400 H) is narrower than 81 deg, re-run the coverage and parked-arm checks.", "status": "UNCONFIRMED: option C's assumption (81 deg horizontal over 1920 px); the user has not named the camera models (#400 H). Every coverage and occlusion number depends on it."},
        "cameras": cams,
    }


if __name__ == "__main__":
    out = Path(__file__).resolve().parents[1] / "layout_10ft_D.json"
    out.write_text(json.dumps(build(), indent=1) + "\n")
    print("wrote", out)
