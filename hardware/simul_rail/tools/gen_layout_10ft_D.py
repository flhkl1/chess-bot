"""Writes hardware/simul_rail/layout_10ft_D.json (the canonical 10 ft option D geometry). Units mm.

Run: python3 hardware/simul_rail/tools/gen_layout_10ft_D.py
The JSON is the source of truth for everything downstream; this script only builds the derived fields
(travel limits, stations, panel tiles, captured-piece slots) so they cannot drift from the inputs. Bump REV and add a
CHANGELOG entry for every change; every result anyone reports must name the rev it ran on.
"""
import json
import math
from pathlib import Path

REV = 13
CHANGELOG = [
    "rev 13 (2026-12-09, geom10; audit 3 + main): S2 the lens is at its true z 676 (the bottom of the camera bodies, not 700 inside the head plate; the post is 632 mm so the head bottom is at 697, carriage N3): minimum horizontal FOV recomputed (88.7 deg bare at the 112 mm king) and camera_assumption.lens_height_table lists the lens height needed for 70.4 (C920), 78 and 81 deg. S4 the servo cradle is OPEN to the plank (carriage option a: servo top 39.6 above the plank, inside the 40 mm box; carry base stays 60; no change for reach10). S5 slot `executed_proven` is gone: `radius_inside_executed_window` is the geometry flag and `executed_status` is read from hardware/simul_rail/executed_slots.json (named run; every slot 'pending' until reach10's rev 11 run 12480 is posted). S10 the cable loop and bungee post get positions (carriage's placeholder envelope behind the Pi box) and 2 collision boxes (22 carriage boxes). S2 also: the requirement survives +-2 deg camera yaw and pitch mounting error (required_hfov_deg, whole degrees, beside the bare 88.7). S12 the 18 slots 5.0 mm from a board edge are listed (captured_slots.slots_near_a_board_edge) with the finger clearance they need pending reach10. N8 graveyard_for requires pool=. N10 rev_label and result_record_rule. NO slot, board, station or travel number moved since rev 12.",
    "rev 12 (2026-12-08, geom10; main's decisions after rev 11; tolerance confirmed by main and reference roles stated, text only, before any run used the file): GEOMETRY UNCHANGED since rev 11 (same boards, stations, slots, travel). (1) T2a/T2b stay LOOSE (main): the far-limit localization is now a NAMED physical test in camera_assumption.far_limit_localization_test with a sim check (tools/check_far_limit_localization_10ft_D.py); fallback = mount T2a/T2b and take a capacity option. (2) The spare-queen pool colour convention is written down: R{row}POOL n 0, 1 = WHITE queens, n 2, 3 = BLACK queens (software: Layout.spare_pool / spare_per_colour in #596). Relabel sheets to rev 12.",
    "rev 11 (2026-12-08, geom10; audit 2 + reach10 + carriage rev 5f; DRAFT, slot field NOT final): driver soft range in the file (travel.driver, commandable_*), stations/slots inside it; platform.base_yaw_deg (-2.5, worst-case sign) read by the sim; NEAR 78 (truck wall bottom z 22 cannot lift; trade in board_near_edge_note); pad 45 / pitch 57, slots clear of the OSB seam, explicit slot z 0, carry constants (60 mm, 0.20..0.35 m); T2a/T2b loose spares; real king heights and min FOV per set (87.8 overall); boxes: cradle 48 wide, mast foot, camera bodies, truck outer walls, belt posts (top 41, static); idler z, tower slots, plank thickness range from carriage rev 5f; radius window PENDING.",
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
NEAR = 78.0                         # rev 11: carriage says the truck's lower outer corner cannot be lifted to 25 (its nut pocket wall); its wall bottom is z 22 at table y 73..75, so the board edge moves to 78 (main's fallback; board edge mark at 78, tape at 80)
BOARD_THICK = 20.0                  # assumed (reach10 harness)
STATION_DX = -170.0                 # the user's station rule: pan axis = board centre - 170
SADDLE_X = [124.0 + 400.0 * k for k in range(8)]   # table agent, 2026-12-08: symmetric about 1524, 160.8 mm from the seams at 305 and 2743

PAD_MM = 45.0                        # the widest base in the sets used: wood_war_admiral_44 king 44 mm, +1 (audit 2 M14)
SLOT_PITCH = PAD_MM + 12.0           # + 12 mm for the fingers (the old 54.8 was fide_c02's 42.8 + 12)
HOME_BACKOFF_MM, FAR_SOFT_MARGIN_MM = 10.0, 20.0    # carriage_driver CarriageConfig.home_backoff_mm / soft_margin_mm; the planner may only command [pan_lo, pan_hi] (audit 2 B1)
BASE_YAW_DEG = -2.5                  # rail_bwood.py harness default (theta -92.5, Nov 23, #220); the real mount sign is unknown, so the wedge is sized for |yaw|
SEAMS_X = [305.0, 2743.0]            # OSB butt joints (table agent)
SEAM_CLEAR_MM = 3.0                  # a slot pad keeps this far from a seam
SLOT_BOARD_GAP = 30.0                # left slot field ends this far from board 0's edge (the column next to it is moved off the seam)
SLOT_X_INNER_L = 279.5               # centre of the left column next to the board: pad 257..302, 3 mm clear of the seam at 305
BELT_POST_TOP_Z = 41.0                # carriage rev 5f (post and cap top 41): 2.5 mm under the thinnest-case plank underside 43.5
TRUCK_WALL_Z0 = 22.0                  # carriage rev 5f: truck wall bottom at table y 73..75 is z 22 (cannot be lifted further: nut pocket wall)
SLOT_COLS, SLOT_ROWS = 5, 7          # per end side: 35 slots; 2 boards x 17 (2 spare queens + 15 captures: the robot takes only the opponent's non-king pieces) = 34, 1 free
PER_BOARD = 17                       # slot indices per board in the SIM interface: 2 spare queens (from the row pool) + 15 captures
CAPTURES = 15
POOL_PER_ROW = 4                     # shared spare queens per row: 2 of each colour (replaces 2 per board)
PAN_LIMIT_DEG = 105.0               # the ONE named pan limit: +-105 deg = 110 minus a 5 deg margin, as reach10's executed runs use (main 12-08; the real range is unconfirmed, #400 D). The slot wedge and its test read it from the file (platform.pan_limit_deg)
WEDGE_MARGIN = 15.0
CAMERA_LENS_Z = 676.0                # the lens at the BOTTOM of the 30 x 30 x 21 camera bodies (z 676..697), not inside the head plate (697..703); audit 3 S2
MOUNT_ERR_DEG = 2.0                  # camera yaw AND pitch mounting error the requirement must survive (main, audit 3 S2): worst case of +-2 deg on each camera independently
LENS_TABLE_FOVS = (70.4, 78.0, 81.0)   # Logitech C920 (70.4), and 78 and 81 deg
ARM_MIN_RADIUS_MM = 170.0            # reach10: kinematic scan 12425 (rev 10, z 0, floor -7, pan +-105, tilt <= 15): reachable 140 (150 at 45 deg) .. 610 mm from the pan axis; executed legs 12398 pass 159..561 and FAIL at 159 (board 0 n=2, 5.65 mm), so the minimum used is 170
ARM_MAX_RADIUS_MM = 600.0            # 610 kinematic (the sweep went to 720: a real limit); executed evidence exists only up to 561
EXECUTED = json.loads((Path(__file__).resolve().parents[1] / "executed_slots.json").read_text())


def executed_status(sid):
    """'passed' / 'failed' / 'not_run' only from the data file's id lists once its status is not 'pending'; otherwise 'pending'. Never from a formula."""
    if EXECUTED["status"] == "pending":
        return "pending"
    for k in ("passed", "failed", "not_run"):
        if sid in EXECUTED[k]:
            return k
    return "pending"


EXECUTED_MAX_RADIUS_MM = 561.0       # the largest radius with an executed pass (12398). Slots between 561 and 600 count ONLY after reach10's rev 11 run of all slots passes them
SLOT_ANGLE_LIMIT_DEG = 100.0         # executed passes at -102 and +101 deg exist; the planner uses +-100
CAPACITY_NEED = 64                   # per row: 4 boards x 15 captures + 4 shared spare queens (2 per colour)
RADIUS_MARGIN_MM = 0.0               # the window values above already carry the margin (170 vs 159 executed, 600 vs 610 kinematic)
CARRY_BASE_ABOVE_PLANK_MM = 60.0     # reach10 (12-08 19:12): carried piece base above the plank top = servo cradle top (40) + 20 clearance; the sim default 30 is BELOW the cradle top
CARRY_AHEAD_M = [0.20, 0.25, 0.30, 0.35]   # hover distances ahead of the pan axis: the cradle spans x 158 +- 22.7 ahead of the axis, so the piece must be >= about 200 mm ahead
FINGER_CHECK_GAP_MM = 10.0           # slots with a pad edge closer than this to a board edge are listed for the finger-clearance check (audit 3 S12)
SLOT_Z_ABOVE_TABLE = 0.0             # the real slots sit on the table top, 20 mm below the board surface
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
    panels, tiles, loose = [], [], []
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
        else:                                   # rev 11: the two right-end spares are LOOSE (printed, not mounted): the slot field needs their table area (slot capacity, audit 2 + reach10)
            loose.append({"tile": t, "name": name, "kind": "spare_loose", "ids": [10 * t, 10 * t + 8], "w_x": TILE_W, "l_y": TILE_L})
        t += 1
    # captured-piece slots, 2 boards per end side, row-major outward from the rail strip, PER_BOARD each.
    # RIGHT end (in front of the arm): SLOT_COLS x SLOT_ROWS grid. LEFT end (behind the arm at the low stop): only slots the pan range can serve from the pan minimum:
    # pan range +-110 deg means a slot may lie at most tan(20 deg) x its lateral offset behind the pan axis (reach10's executed smoke, 12-08), so x >= pan_min - 0.364 |y| + WEDGE_MARGIN.
    pan_lo, pan_hi = c_lo + PAN_OFFSET + HOME_BACKOFF_MM, c_hi + PAN_OFFSET - FAR_SOFT_MARGIN_MM       # the driver's COMMANDABLE pan-axis range (carriage_driver soft limits)
    ang_lim = SLOT_ANGLE_LIMIT_DEG - abs(BASE_YAW_DEG)             # geometric pan-angle limit: the +-100 deg of the executed legs less the base-yaw tolerance (worst-case sign, 97.5 deg)
    seam_ok = lambda x: all(abs(x - sx) >= PAD_MM / 2 + SEAM_CLEAR_MM for sx in SEAMS_X)
    x_left_edge = BOARD_CX[0] - BOARD_MM / 2

    def best_station(x, y):
        """The commandable pan-axis position nearest the station rule (x + STATION_DX) from which the slot lies inside the radius window and the pan-angle limit; None if there is none."""
        best = None
        for i in range(int(pan_hi - pan_lo) + 1):
            st = pan_lo + i
            rad = math.hypot(x - st, y)
            if not (ARM_MIN_RADIUS_MM + RADIUS_MARGIN_MM <= rad <= ARM_MAX_RADIUS_MM - RADIUS_MARGIN_MM):
                continue
            ang = math.degrees(math.atan2(abs(y), x - st))
            if ang > ang_lim:
                continue
            d = abs(st - (x + STATION_DX))
            if best is None or d < best[0]:
                best = (d, st, rad, ang)
        return best
    slots = []
    supply = {}
    for row, sgn in ((1, -1), (2, 1)):
        pools = {}
        for side in "LR":
            cand = []
            for r in range(9):
                y = sgn * (RAIL_STRIP + SLOT_PITCH / 2 + r * SLOT_PITCH)
                if abs(y) + PAD_MM / 2 > TABLE_HALF_Y - END_MARGIN:
                    continue
                rowc = []
                for c in range(SLOT_COLS + 1):
                    x = (SLOT_X_INNER_L - c * SLOT_PITCH) if side == "L" else (TABLE_X1 - (END_MARGIN + SLOT_PITCH / 2 + c * SLOT_PITCH))
                    if side == "R" and c >= SLOT_COLS:
                        break
                    if x - PAD_MM / 2 < END_MARGIN - 1e-6 or x + PAD_MM / 2 > (x_left_edge - SLOT_BOARD_GAP if side == "L" else TABLE_X1 - END_MARGIN) + 1e-6:
                        continue
                    if not seam_ok(x):
                        continue                     # a pad on the OSB butt joint would tilt the base
                    if any(x - PAD_MM / 2 < t["x"] + t["w_x"] / 2 and t["x"] - t["w_x"] / 2 < x + PAD_MM / 2 and y - PAD_MM / 2 < t["y"] + t["l_y"] / 2 and t["y"] - t["l_y"] / 2 < y + PAD_MM / 2 for t in tiles):
                        continue                     # a spare ChArUco tile (T1a/T1b) sits here
                    bs = best_station(x, y)
                    if bs is None:
                        continue                     # no commandable station serves it inside the radius window and the pan-angle limit
                    rowc.append((x, y, bs[1], bs[2], bs[3]))
                cand += sorted(rowc)
            pools[side] = cand
        # boards 0, 1 use the left end, boards 3, 2 the right end; board 1's captures that do not fit on the left go to the right end after boards 3 and 2; the row's 4 spare-queen pool slots are the last right-end ones
        supply[row] = (len(pools["L"]), len(pools["R"]), sum(1 for c in pools["L"] + pools["R"] if c[3] <= EXECUTED_MAX_RADIUS_MM))
        total = len(pools["L"]) + len(pools["R"])
        assert total >= CAPACITY_NEED, f"slot capacity row {row}: {total} < {CAPACITY_NEED} (margin {total - CAPACITY_NEED}); left {len(pools['L'])}, right {len(pools['R'])}: bring options A-D to main"
        left, right = pools["L"], pools["R"]
        assign = [(0, c) for c in left[:CAPTURES]] + [(1, c) for c in left[CAPTURES:2 * CAPTURES]]
        short = 2 * CAPTURES - len(assign)
        assign += [(3, c) for c in right[:CAPTURES]] + [(2, c) for c in right[CAPTURES:2 * CAPTURES]] + [(1, c) for c in right[2 * CAPTURES:2 * CAPTURES + short]]
        pool_c = right[2 * CAPTURES + short:2 * CAPTURES + short + POOL_PER_ROW]
        assert len(assign) == 4 * CAPTURES and len(pool_c) == POOL_PER_ROW, (row, len(assign), len(pool_c))
        count = {}

        def emit(name, n, cd):
            x, y, st, rad, ang = cd
            slots.append({"board": name, "n": n, "x": round(x, 2), "y": round(y, 2), "z0_above_table": SLOT_Z_ABOVE_TABLE, "radius_from_station_mm": round(rad, 1), "angle_deg": round(ang, 1),
                          "radius_inside_executed_window": rad <= EXECUTED_MAX_RADIUS_MM, "executed_status": executed_status(f"{name}#{n}"), "pad_mm": PAD_MM, "station_pan_x": round(st, 2)})
        for bi, cd in assign:
            n = count.get(bi, 2)
            count[bi] = n + 1
            emit(f"R{row}B{bi}", n, cd)
        for k, cd in enumerate(pool_c):
            emit(f"R{row}POOL", k, cd)
    left_count = supply[1][0]
    far = sorted(sl["n"] for sl in slots if sl["board"] == "R1B1" and sl["x"] > TABLE_X1 / 2)
    # audit 3 S12: slots whose PAD edge is close to a board's 20 mm tall edge: the open gripper fingers reach past the piece and must clear it
    def edge_gap(sl):
        best = 1e9
        for b in boards:
            dx = max(b["x_left"] - (sl["x"] + PAD_MM / 2), (sl["x"] - PAD_MM / 2) - b["x_right"], 0.0)
            ys = sorted((b["y_near"], b["y_far"]))
            dy = max(ys[0] - (sl["y"] + PAD_MM / 2), (sl["y"] - PAD_MM / 2) - ys[1], 0.0)
            best = min(best, math.hypot(dx, dy))
        return best
    near_edge = sorted(f"{sl['board']}#{sl['n']}" for sl in slots if edge_gap(sl) < FINGER_CHECK_GAP_MM)
    edge_min = min(edge_gap(sl) for sl in slots)
    overflow = {"board_index": 1, "from_n": far[0], "count": len(far), "carriage_trip_mm": round(max(sl["x"] for sl in slots if sl["board"] == "R1B1" and sl["x"] > TABLE_X1 / 2) - 170 - (BOARD_CX[1] - 170), -2)} if far else None
    cams = []
    for sgn, row in ((1, 2), (-1, 1)):
        for cx in (-365.0, -215.0):
            cams.append({"name": f"C_row{row}_x{int(cx)}", "row": row, "platform_x": cx, "platform_y": sgn * 75.0, "z_above_table": CAMERA_LENS_Z, "hfov_deg": 81.0,
                         "image_px": [1920, 1080], "aim": None, "model": "UNKNOWN (user to say; 81 deg along 1920 px is option C's assumption)"})
    return {
        "variant": "10ft-D", "rev": REV, "rev_label": f"rev {REV}", "result_record_rule": "Every result, sheet and guide caption takes its rev from THIS field (rev_label) and records the layout file's sha256 too: a change after any run has used the file bumps the rev, text-only changes included (main, audit 3 N10).", "changelog": CHANGELOG, "status": "DRAFT, NOT FROZEN (main declares the freeze)", "units": "mm",
        "frame": "x along the rail from the table's left end (0..3048); y across, 0 = the rail line (table centre line); row 2 at y > 0 (the +y row, panels N), row 1 at y < 0 (panels S); platform-frame points (platform_*) are relative to the plank centre. World y of the sim = y + world_y_offset_mm (layout_Bwood puts the rail at 609.6).",
        "world_y_offset_mm": TABLE_HALF_Y, "table_top_z_world": TOP_Z,
        "table": {"x0": 0.0, "x1": TABLE_X1, "y0": -TABLE_HALF_Y, "y1": TABLE_HALF_Y, "width": 2 * TABLE_HALF_Y,
                  "note": "4 x 8 OSB sheet plus two 12 in end strips (seams at x = 305 and 2743); top dimensions are parameters of the table agent until the freeze"},
        "rail": {"tubes_y": [-TUBE_Y, TUBE_Y], "tube_x0": 0.0, "tube_x1": TABLE_X1, "tube_od": 23.4, "tube_axis_z_above_table": 30.0,
                 "saddle_x": SADDLE_X, "saddle_len": 40.0, "saddle_seam_clearance_min": 25.0, "seams_x": [305.0, 2743.0],
                 "saddle_note": "PROVISIONAL: 8 per tube at 400 mm pitch from x = 124 (sheet A), so saddles sit at 124 + 400k: no saddle across a seam (nearest seam 160.8 mm away); the table agent owns the final positions",
                 "end_stop_len": END_STOP, "end_stop_x": [END_STOP, TABLE_X1 - END_STOP],
                 "saddle_half_width": 6.5, "saddle_height": 20.0, "end_stop_half_width": 25.0, "end_stop_height": 32.0},
        "platform": {"plank": {"x0": -227.0, "x1": 298.0, "y0": -76.2, "y1": 76.2, "thickness": 18.3, "thickness_range": [17.5, 18.5], "thickness_note": "design range (carriage); the underside is 62 - thickness, 43.5..44.5"},
                     "top_above_table": 62.0, "truck_x": TRUCK_X, "truck_len": TRUCK_LEN, "truck_half_width_y": 34.0,
                     "arm_base_x": [-13.2, 73.8], "arm_base_y": [-55.3, 55.3], "arm_base_frame": {"x": [-18.5, 79.1], "y": [-60.6, 60.6]}, "arm_facing": "+x (pan 0 points along +x; carriage rev 4, from so101_long.xml)",
                     "lugs": {"front": {"x": 78.8, "y": [-40.0, 40.0]}, "rear": {"x": -23.2, "y": [-35.0, 35.0]}, "boss_radius": 9.0}, "pan_axis_offset": PAN_OFFSET, "pan_axis_offset_range_feasible": [-32.0, 49.0],
                     "base_yaw_deg": BASE_YAW_DEG, "base_yaw_note": "tolerance of the arm's pan-0 direction about the rail-perpendicular: the sim harness has used -2.5 since Nov 23 (rail_bwood theta -92.5); the real mount sign is UNKNOWN, so the pan wedge is sized for |yaw| (platform.pan_limit_deg - |yaw|). Install check: pan 0 perpendicular to the rail within +-2.5 deg",
                     "pan_axis_offset_note": "from carriage rev 3 (free in [-32, +49] by plank length); 48 is what every reach scan used; NOT measured",
                     "keepout_radius_about_pan_axis": 79.6, "pan_limit_deg": PAN_LIMIT_DEG,
                     "rear_truck_towers": {"x": [TRUCK_X[0] - TRUCK_LEN / 2, TRUCK_X[0] + TRUCK_LEN / 2], "abs_y": [24.0, 58.0], "height_above_plank": 9.0, "slot_x": [-105.2, -39.2], "source": "carriage rev 5: truck centre -72.2 +- 32, tower y +-17 about the tube axis"},
                     "idler_hangers": {"inserts": [[126.0, 8.0], [190.0, 8.0]], "bolt": "M5 x 30 up into a flanged M5 insert in the plank underside, one per idler (no fork)", "idler": "20T GT2 smooth, OD 16, flange 18, 11 high", "idler_z_below_plank_underside": [-14.2, -3.2], "spacer": {"od": 7.6, "id": 5.4, "length": 3.2, "flange_od": 12.0, "qty": 4}, "source": "hardware/simul_rail/manual/rev3_parts.py (PR #591)"}, "tower_slots": {"rear": [-105.2, -39.2], "front": [203.0, 269.0], "width_y": [38.0, 44.0]},
                     "mast": {"post_x": -190.0, "post_y": 0.0, "post_size": 25.4, "z0": 62.0, "z1": 697.0, "camera_head": {"x0": -380.0, "x1": -170.0, "y0": -90.0, "y1": 90.0, "z0": 697.0, "z1": 703.0},
                              "mast_foot": {"x0": -222.0, "x1": -118.0, "y0": -55.0, "y1": 55.0, "z0": 62.0, "z1": 98.0, "source": "rev3_parts.mast_foot bounds (carriage); z = plank top to plank top + 36"},
                              "cable_loop_and_bungee_post": {"in_collision_boxes": True, "design_position": "carriage's placeholder envelope behind the Pi box (the design position until carriage places them: D step 10 gives only the loop radius, 100 mm; nothing of the arm gets behind platform x -134, pan limit 105 deg)", "envelope": {"x0": -360.0, "x1": -259.0, "y0": -100.0, "y1": 100.0, "z0": 0.0, "z1": 200.0, "frame": "platform x, y; z above the TABLE"}, "box_z_from": 62.0, "box_note": "the sim boxes cover the envelope above the plank top (z 62..200): below it the plank and the table side are not touched by the arm", "bungee_post_box": "the same envelope until carriage gives the post's own size (the post stands inside the loop)", "note": "Real parts, so they have positions (main). If the arm's sweep hits them the final re-run finds out; the envelope moves with the platform and is 125 mm or more behind anything the arm reaches (carriage)."}, "camera_bodies": {"size": [30.0, 30.0, 21.0], "z0": 676.0, "z1": 697.0, "note": "one 30 x 30 x 21 body under the head plate at each camera position (placeholder until the camera models are known, #400 H)"},
                              "pi_box": {"x0": -258.7, "x1": -202.7, "y0": -63.0, "y1": 63.0, "z0": 75.0, "z1": 181.0},
                              "dc_converter": {"source": "carriage rev 5d (hardware/simul_rail/manual/rev3_parts.py, #591 6eacf0dd): printed plate 92 x 60 x 7 on the post rear face at z 210..270, printed DIN rail on it, converter on the rail; envelope = plate + rail + converter, widest case; z 195..285 for the DDR",
                                              "ddr_60g_5": {"x0": -268.1, "x1": -202.7, "y0": -46.0, "y1": 46.0, "z0": 195.0, "z1": 285.0, "used_with": "Pi 4"},
                                              "rsd_60g_5": {"x0": -234.7, "x1": -202.7, "y0": -64.0, "y1": 64.0, "z0": 210.0, "z1": 270.0, "used_with": "Pi 5 (128 x 60 x 25 on the plate: 128 across y, 60 high, 25 + 7 deep)"}}},
                     "front_truck_towers": {"x": [204.0, 268.0], "abs_y": [24.0, 58.0], "height_above_plank": 9.0},
                     "belt_anchor_posts": {"x_centres": [15.0, 3033.0], "y": 0.0, "footprint": [26.0, 30.0], "y_half": 15.0, "z": [0.0, BELT_POST_TOP_Z], "on": "end joist between the tubes", "note": "static box; the plank underside is at 43.7 (audit 2 B2: top must stay below it, carriage chooses the value)"},
                     "truck_outer_walls": {"x_centres": TRUCK_X, "len": TRUCK_LEN, "abs_y": [65.0, 75.0], "z": [TRUCK_WALL_Z0, 42.0], "note": "carriage rev 5f safe box: x +-32 of each truck centre, |y_tube| <= 34 (table y up to 75), z 22..42 (wall bottom z 22 for table y 73..75, lowest outer nut 28); the tube-bore side is left out so the boxes do not overlap the static tubes. A board top is 20: with NEAR 78 the margin is 3 mm in y and 2 mm in z"},
                     "tower_slots": {"width_y": [38.0, 38.0], "y": [[22.0, 60.0], [-60.0, -22.0]], "truck_bolt_holes": "round 5.8 at y +14, +68; slots 5.8 x 7.8 (+-1 mm in y) at y -14, -68, at the truck centres", "source": "carriage rev 5f"},
                     "option_R_recessed_servo": {"adopted": False, "plank_pocket": {"x": [122.8, 168.2], "y": [-17.5, 7.3]}, "no_box_above_plank": True, "pulley_axis": [158.0, -5.1], "belt_z_above_table": 12.0, "belt_z_range": [10.5, 13.7], "idlers_hung_lower": True, "anchor_post_z": 12.0, "fails_part_checks": ["anchor post: no room for a screw row under the belt on the 8 mm base", "idler hangers: 24 mm sleeves, single M5 overstressed", "idler A: insert 0.7 mm from the pocket, must move to x 106.8 or less"], "belt_clearances_mm": {"table_top": 9.0, "saddles": 33.8, "tubes": 28.6, "end_stops": 15.3, "trucks": 8.2}, "source": "carriage item H, 2026-12-08"},
                     "servo_cradle": {"x0": 128.0, "x1": 188.0, "y0": -29.1, "y1": 18.9, "height_above_plank_max": 40.0, "servo_size": [45.4, 24.8, 39.6], "holes": {"m4_clearance_mm": 4.5, "counterbore": [8.5, 3.0], "positions": [[134.0, -24.6], [182.0, -24.6], [158.0, 14.4]], "into": "owned M4 x 10 inserts in the plank", "pocket": "OPEN TO THE PLANK (carriage, audit 3 S4 option a): no pocket floor, the servo rests on the bare plank and its output boss enters the 16 mm plank bore; walls 16 high. The 39.6 mm servo height is the repo STL, NOT a measurement (#400): if the real servo is taller than 40, re-box then", "servo_top_above_plank_mm": 39.6, "pocket_floor_mm": 0.0, "box_margin_mm": 0.4}, "servo_axis": [158.0, -5.1], "note": "IN FRONT of the base, outside the keep-out by 0.4 mm: reach10 to collision-check the arm sweeping over x 128..188, y -24..14, z 62..102"},
                     "pulley": {"axis": [158.0, -5.1], "flange_radius": 21.0}, "idlers": [{"x": 126.0, "y": 8.0, "r": 8.0}, {"x": 190.0, "y": 8.0, "r": 8.0}], "belt_anchor_x": [15.0, 3033.0], "belt_y": 0.0, "belt_z_above_table": 35.0,
                     "source": "carriage rev 3 message to geom10, 2026-12-08 (PR #591 hardware/simul_rail/tools/carriage_layout.py)"},
        "travel": {"platform_centre_x": [c_lo, c_hi], "pan_axis_x": [c_lo + PAN_OFFSET, c_hi + PAN_OFFSET], "stroke_mm": c_hi - c_lo, "driver_stroke_mm": c_hi - c_lo - HOME_BACKOFF_MM,
                   "driver": {"home_backoff_mm": HOME_BACKOFF_MM, "far_soft_margin_mm": FAR_SOFT_MARGIN_MM, "near_soft_margin_mm": 0.0, "note": "CarriageConfig.for_layout reads these (audit 2 B1)"},
                   "commandable_platform_centre_x": [c_lo + HOME_BACKOFF_MM, c_hi - FAR_SOFT_MARGIN_MM], "commandable_pan_axis_x": [c_lo + PAN_OFFSET + HOME_BACKOFF_MM, c_hi + PAN_OFFSET - FAR_SOFT_MARGIN_MM],
                   "commandable_note": "what the driver will actually accept (x = 0 is home_backoff past the stall, far soft limit is stroke - soft margin); the planner and every station / slot station must lie inside it",
                   "driver_stroke_note": "src/robot/carriage_driver.py CarriageConfig.for_layout: homing stalls at the c_lo stop, backs off home_backoff_mm (10) and defines x = 0 there, so the far stop is at x = stroke_mm = 2615.8 - 10 = 2605.8. This is the home backoff, NOT the soft margins (soft_margin_mm 20 only shortens the far soft limit to 2585.8). The platform-centre travel 134.2..2750.0 (stroke 2615.8) is unchanged since rev 5.",
                   "rule": "platform centre: tube end + 30 mm stop + truck extent (rear truck -104.2, front +268.0); pan axis = platform centre + pan_axis_offset"},
        "boards": boards, "board_near_edge_note": "NEAR 78 (was 75 to rev 10): carriage rev 5f cannot lift the truck wall bottom above z 22 at table y 73..75 (nut pocket wall), so the board edge moves to 78. TRADE: +3 mm in y and +2 mm in z of truck-to-board clearance (board top 20, wall bottom 22) against 3 mm MORE REACH to the far row. Rev 11 executed runs must report far-row error, tilt and lean at 78 next to rev 10's at 75 (board 0 passed all 64 squares at 75; a7->c5 place was 7.0 mm); any square that passed at 75 and fails at 78 goes back to main. Board edge mark at 78, tape at 80.", "board_station_dx": STATION_DX, "board_shift_x": BOARD_SHIFT_X, "board_base_centres_x": [567.0, 1205.0, 1843.0, 2481.0],
        "charuco": {"dictionary": "DICT_4X4_250", "tile_w_x": TILE_W, "tile_l_y": TILE_L, "panels": panels, "loose_spares": loose, "tiles": tiles},
        "captured_slots": {"pitch": SLOT_PITCH, "per_board": PER_BOARD, "captures_per_board": CAPTURES, "spare_pool_per_row": POOL_PER_ROW, "pad_mm": PAD_MM,
                           "order": "SHARED SPARE-QUEEN POOL (rev 11): each board has captures n = 2..16 (15, the robot takes only the opponent's non-king pieces); each ROW has one pool of 4 spare queens, board id R{row}POOL n = 0..3 (2 of each colour: n 0, 1 = the two WHITE queens, n 2, 3 = the two BLACK queens), shared by the row's 4 boards. SIM INTERFACE: simul_layout_10ft.graveyard_for gives a board its 17-slot list = pool n 0, 1 (the sim's slots 0, 1 = Layout.spare_slot) + its captures n 2..16. SOFTWARE (#596, done): Layout.spare_slot(white, n) maps to the row pool by colour (white n 0, 1, black n 2, 3), first_free_slot is 4, and the pool state is ROW-level: one spare_pool.SparePool owned by whoever runs the row's four games, shared by the four boards' worlds (a promotion on one board consumes a slot the others then cannot use; an empty pool emits spare_queen_pool_empty, 'ask the human for a queen'). NOT done: the orchestrator does not create the shared pool yet.",
                           "capacity": {"need_per_row": CAPACITY_NEED, "supply_per_row": [supply[1][0] + supply[1][1], supply[2][0] + supply[2][1]], "margin_per_row": [supply[1][0] + supply[1][1] - CAPACITY_NEED, supply[2][0] + supply[2][1] - CAPACITY_NEED], "left_right_supply": [list(supply[1][:2]), list(supply[2][:2])],
                                        "supply_if_only_inside_executed_radius_window": [supply[1][2], supply[2][2]], "executed_provenance": {k: EXECUTED[k] for k in ("status", "run", "run_on_layout_rev", "run_on_layout_sha256")}, "executed_counts": {st: sum(1 for sl in slots if sl["executed_status"] == st) for st in ("pending", "passed", "failed", "not_run")}, "note": "supply = pad positions on the end fields that some commandable station serves inside the radius window and the pan-angle limit (97.5 deg = 100 less the base-yaw tolerance). The margin is the slack over 64. Slots with radius_inside_executed_window false lie between 561 and 600 mm from their station, and NO slot is 'passed' until a named run lists it in hardware/simul_rail/executed_slots.json (executed_status): they COUNT ONLY after reach10's rev 11 run of all slots passes them; if any fail, re-run the capacity assert without them and, below 64, bring options A-D (gaps between boards, a magazine on the carriage, a chute, smaller pads) to main."},
                           "arm_radius_window_mm": [ARM_MIN_RADIUS_MM, ARM_MAX_RADIUS_MM], "radius_margin_mm": RADIUS_MARGIN_MM, "executed_max_radius_mm": EXECUTED_MAX_RADIUS_MM, "slot_angle_limit_deg": SLOT_ANGLE_LIMIT_DEG,
                           "radius_window_sources": "kinematic scan 12425 (rev 10, z 0, floor -7, pan +-105, tilt <= 15): 140 (150 at 45 deg) .. 610 mm at 0, 45, 86, -86, 100 deg, sweep to 720 so 610 is a real limit; executed legs 12398 (rev 10, slot z 0, raised pads removed, spares off the pads, hover 60 mm, IK_SERVO=ff, pan +-105; boards 0, 4, 1, 51 legs, 48 pass): radius 159..561 mm and angles -102..+101 pass; board 0 n=2 at r 159 FAILS (5.65 mm) -> minimum 170; n=0 (112 mm) and n=1 (126 mm) are unreachable from the station. Max 600 is kinematic only above 561.",
                           "slots_near_a_board_edge": {"gap_mm_min_any_slot": round(edge_min, 1), "listed_if_gap_below_mm": FINGER_CHECK_GAP_MM, "ids": near_edge, "count": len(near_edge), "needed_clearance_mm": "finger half-thickness + 3 mm (the planner's own collision check uses 2 mm)", "needed_clearance_status": "PENDING reach10: the sim's jaw dimensions and the measured minimum distance between open/closed jaws and the board edge on these legs (run 12480 does not log it); the real gripper must be measured at the robot (#400)", "rule": "if the measured finger clearance is short, move these slots (widen the gap to the board) and re-run the capacity assert; do not move them before reach10 reports"}, "overflow_to_far_end": overflow, "slot_note": "Board 1's captures that do not fit on the left end are laid at the RIGHT end of the table (overflow_to_far_end: from n, count): a carriage trip of about 1.8 m per such capture (about 26 s at 70 mm/s plus acceleration), only on the late captures of board 1. The guide and the planner must say so. Near-base slots under 170 mm (rev 10's n0 to n2) are gone from the field: no commandable station serves them inside the pan-angle limit (a station at least 127 mm away along the rail lies to their right, putting them behind the arm at 138 deg); reach10's shifted-carriage legs may bring some back.",
                           "slot_surface": {"z_above_table": SLOT_Z_ABOVE_TABLE, "board_top_above_table": BOARD_THICK, "note": "the real slots sit on the TABLE TOP, 20 mm below the board surface; the sim must put slot pads at z_above_table, not at board height"},
                           "carry_base_above_plank_mm": CARRY_BASE_ABOVE_PLANK_MM, "carry_ahead_m": CARRY_AHEAD_M, "carry_note": "software constants (reach10 derivation): a held piece is carried with its base 60 mm above the plank top (servo cradle top 40 + 20) and hovered 0.20..0.35 m ahead of the pan axis, past the cradle front edge",
                           "slots": slots,
                           "note": "15 captures + 2 spare queens per board (the robot takes only the opponent's non-king pieces; main 12-08: 15 is right). 30 captures per board do NOT fit: see PR #594. Candidate: reach NOT yet checked (reach10)."},
        "camera_assumption": {"hfov_deg": 81.0, "image_px": [1920, 1080], "reading_rule": "The board is READ (all 64 squares and piece tops) only at its reading station (platform x = station_platform_x) with the arm parked at the stock SO-101 rest; slide stations are for reaching, not for reading. Camera positions stay as listed. WHAT THE CAMERAS MUST BE: at each set's real king height the row's pair sees every square and piece top only if the horizontal FOV is at least min_hfov_deg_overall (numbers per piece set in min_hfov_deg_by_set; recommended_hfov_deg adds the margin; the 81 deg of option C is NOT enough for any king above about 52 mm: the guide must say so). A wider lens OR a taller mast works: lens_height_table lists the lens height each FOV needs. Re-run the coverage and parked-arm checks when the real FOV is known (#400 H)", "status": "UNCONFIRMED: option C's assumption (81 deg horizontal over 1920 px); the user has not named the camera models (#400 H). Every coverage and occlusion number depends on it."},
        "cameras": cams,
    }


BOARD_SETS = {1: ["fide_c02", "dgt_plastic_95", "wood_war_admiral_44", "polyhaven_staunton"], 2: ["fide_c02", "polyhaven_staunton", "dgt_plastic_95", "kripner"]}   # rail_bwood.BW_SETS (the executed 10 ft boards)
KING_MM = {"fide_c02": 95.0, "dgt_plastic_95": 95.0, "wood_war_admiral_44": 112.0, "polyhaven_staunton": 63.0, "kripner": 63.0}   # ik_chess.geometry.SET_KING_HEIGHT / mesh_profiles (kripner: the native 63 mm profile, not a measured set)
BASE_MM = {"fide_c02": 42.8, "dgt_plastic_95": 42.5, "wood_war_admiral_44": 44.0}              # piece_sets.json (polyhaven, kripner: not in that file at this SHA)


def with_camera_numbers(L):
    """camera_assumption gets the MINIMUM horizontal FOV per piece set (king height) and overall: the smallest at which both cameras of a row see all 64 squares and piece tops from the board's reading station (audit 2 B4)."""
    import importlib.util
    spec = importlib.util.spec_from_file_location("camcheck", Path(__file__).with_name("check_layout_10ft_D_cameras.py"))
    cc = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(cc)
    by_set = {}
    for name, h in KING_MM.items():
        bs = [b for b in L["boards"] if BOARD_SETS[b["row"]][b["index"]] == name]
        by_set[name] = {"king_mm": h, "boards": [b["id"] for b in bs], "min_hfov_deg": cc.min_hfov_deg(L, h, bs), "min_hfov_deg_with_mount_error": cc.min_hfov_deg(L, h, bs, err=MOUNT_ERR_DEG)}
    allv = [v["min_hfov_deg"] for v in by_set.values()]
    L["camera_assumption"]["min_hfov_deg_by_set"] = by_set
    L["camera_assumption"]["min_hfov_deg_overall"] = None if None in allv else max(allv)
    ov = L["camera_assumption"]["min_hfov_deg_overall"]
    L["camera_assumption"]["lens_z_above_table"] = CAMERA_LENS_Z
    ove = max(v["min_hfov_deg_with_mount_error"] for v in by_set.values())
    L["camera_assumption"]["min_hfov_deg_overall_with_mount_error"] = ove
    L["camera_assumption"]["required_hfov_deg"] = math.ceil(ove)
    L["camera_assumption"]["mount_error_deg"] = MOUNT_ERR_DEG
    L["camera_assumption"]["required_hfov_note"] = "REQUIREMENT: horizontal FOV of at least required_hfov_deg (the worst-case minimum with every camera yawed AND pitched by +-mount_error_deg, rounded UP to a whole degree). The bare minimum without mounting error (min_hfov_deg_overall) is stated beside it for reference only."
    tbl = {}
    for fov in LENS_TABLE_FOVS:
        row = {}
        for name, h in KING_MM.items():
            bs = [b for b in L["boards"] if BOARD_SETS[b["row"]][b["index"]] == name]
            row[name] = {"king_mm": h, "min_lens_z_above_table_mm": cc.min_lens_z(L, fov, h, bs, err=MOUNT_ERR_DEG), "min_lens_z_no_mount_error_mm": cc.min_lens_z(L, fov, h, bs)}
        row["all_sets_min_lens_z_above_table_mm"] = max(v["min_lens_z_above_table_mm"] for v in row.values() if v["min_lens_z_above_table_mm"] is not None)
        row["all_sets_min_lens_z_no_mount_error_mm"] = max(v["min_lens_z_no_mount_error_mm"] for k, v in row.items() if isinstance(v, dict) and v["min_lens_z_no_mount_error_mm"] is not None)
        tbl[f"{fov:g}"] = row
    L["camera_assumption"]["lens_height_table"] = {"hfov_deg": tbl, "note": "Lowest lens height (mm above the table, cameras at the file's x and y, aimed at their row's board centre, 20 px frame margin, 1 mm resolution) at which BOTH cameras of each row see all 64 squares and all 64 piece tops (king top) of every board of that piece set from the reading station with every camera yawed and pitched by +-mount_error_deg (min_lens_z_no_mount_error_mm: without), for a camera of that horizontal FOV. 70.4 deg is a Logitech C920 (1920 x 1080, 16:9). The lens now sits at 676 (the bottom of the camera bodies); the post would have to rise by (table value - 676) mm. Purely optical: a taller mast also needs a stiffer post (the 37 Hz sway figure was for 635 mm), a taller foot and a re-run of the parked-arm occlusion, which are NOT done.", "lens_z_now": CAMERA_LENS_Z}
    L["camera_assumption"]["min_hfov_note"] = "smallest horizontal FOV (1920 px wide, cameras where they are, 20 px frame margin) at which BOTH cameras of the row see all 64 squares and all 64 piece tops (king top, set's real king height) from the board's reading station; the camera choice must reach the overall value. The sets are the 10 ft executed boards (rail_bwood.BW_SETS)."
    L["camera_assumption"]["boards_sets"] = {b["id"]: {"piece_set": BOARD_SETS[b["row"]][b["index"]], "king_mm": KING_MM[BOARD_SETS[b["row"]][b["index"]]]} for b in L["boards"]}
    L["camera_assumption"]["tiles_at_travel_limits"] = {"limit_lo": 2, "limit_hi": 0, "note": "REV 11 TRADE (audit 2 slot capacity): T2a and T2b are loose spares, so at the FAR travel limit (platform x 2750) the camera pairs see NO ChArUco tile (50 of 64 squares and 56 of 64 piece tops of board 3 are in view); at the near limit T1a and T1b give 2 tiles. Mounting the two right-end tiles costs 7 to 8 slots (supply 59 to 60 < 64). The carriage then localizes at the far end on the board squares and its last tile fix. Main decides: keep, or mount the tiles and take options A-D."}
    import importlib.util as _iu
    sp = _iu.spec_from_file_location("farloc", Path(__file__).with_name("check_far_limit_localization_10ft_D.py"))
    fm = _iu.module_from_spec(sp)
    sp.loader.exec_module(fm)
    sim = fm.main(None, None)
    up = lambda v, q: round(math.ceil(v / q - 1e-9) * q, 3)         # rounded UP to a coarse step so a different cv2/numpy build cannot make the file stale
    sim = {"platform_x": sim["platform_x"], "sigma_px": sim["sigma_px"], "trials": sim["trials"], "result_rounded_up_to": "0.5 mm, 0.1 deg",
           "rows": {k: {"corners_in_view_per_camera": v["corners_in_view_per_camera"], "platform_x_error_mm_p95": up(v["platform_x_error_mm_p95"], 0.5),
                        "platform_y_error_mm_p95": up(v["platform_y_error_mm_p95"], 0.5), "rotation_error_deg_p95": up(v["rotation_error_deg_p95"], 0.1)} for k, v in sim["rows"].items()}}
    L["camera_assumption"]["far_limit_localization_test"] = {
        "name": "FAR-LIMIT LOCALIZATION (physical test, named)",
        "procedure": "Drive the carriage to the far soft limit (platform x 2750, pan axis 2778). With the arm parked at the stock rest, take one frame from each camera of a row and localize the platform from board 3's visible inner corners (the board is a planar corner target; no ChArUco tile is in view there). Repeat on both rows, five times each, moving off and homing between repeats.",
        "pass": "Recovered platform position within 3 mm in x and y and yaw within 0.3 deg of the independent reference (the homed rail x from the driver and the ruler-measured y), at 95 percent over the repeats, with at least 30 of the 49 inner corners matched (the rig matched 42 of 49 at 0.58 px).",
        "tolerance_status": "confirmed by main 12-08 (proposed by geom10: 3 mm is the grasp budget the planner can absorb, reach10's executed legs pass within about 3 to 7 mm; reading itself needs only well under half a square, 28.5 mm).", "reference_roles": "The homed carriage is the PRIMARY x reference (main, 12-08); the board-3 corner fit is the CHECK on it.",
        "fallback": "If it fails: mount T2a and T2b at the right table end (x 2993, y +-(100 + 90)) and take a slot-capacity option A-D (costs 7 to 8 slots, supply 59 to 60 < 64).",
        "sim_check": "tools/check_far_limit_localization_10ft_D.py (pinhole, ideal corners, 0.58 px Gaussian noise, cv2.solvePnP per camera, pair averaged): see sim_result. Not a render: no lens distortion, blur or mis-detections.",
        "sim_result": sim}
    return L


if __name__ == "__main__":
    out = Path(__file__).resolve().parents[1] / "layout_10ft_D.json"
    out.write_text(json.dumps(with_camera_numbers(build()), indent=1) + "\n")
    print("wrote", out)
