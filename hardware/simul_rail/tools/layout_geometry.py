"""Machine-readable geometry of the three simul-rail variants, for the Blender/render agent and for checks (docs/SIMUL_RAIL.md sections 3b-3d; issue #202). Every number is derived and checked here.
  R   one row of 8 boards on TWO 8 ft x 30 in folding tables end to end, twin MGN15 rails, 10 strut cross-bars, arm faces the boards          -> ../layout_R_one_row.json
  B   two rows of 4 facing on the same two tables SIDE BY SIDE (seam = rail), twin rails, 5 strut cross-bars across both tables, arm along the rail -> ../layout_B_two_rows.json
  B-  as B with ONE rail line (two blocks)                                                                                                       -> ../layout_Bminus_two_rows_one_rail.json
Frame (all variants): millimetres; X along the long table edge from the LEFT end (0..2438.4 per table, R: 0..4876.8), Y across: R from the NEAR (carriage-side) table edge towards the far edge; B from the outer edge of row 1
(y = 0) over the seam (y = 762) to the outer edge of row 2 (y = 1524); Z up from the floor (table top z = 737). Clock: the sim's 100 x 40 x 35 mm clock block (Layout.clock_size) on a strut cross-bar, long axis across the table.
python layout_geometry.py"""
import json
from pathlib import Path

OUT = Path(__file__).resolve().parents[1]
TL, TW, TH = 2438.4, 762.0, 737.0                       # one table: 8 ft x 30 in, top at 29 in (ASSUMED)
SQ, BORDER, GAP = 57.0, 25.0, 70.0
BW = 8 * SQ + 2 * BORDER                                 # 506
PITCH = BW + GAP                                         # 556
BAR = dict(w=41.3, h=41.3)                               # 1-5/8 in strut channel
CLOCKS = {   # real clocks: long (across the table, along y), short (along the rail), height, mm; sources and prices in docs/SIMUL_RAIL.md section 3e
    "DGT 1001 universal game timer": dict(long=155.0, short=60.0, h=42.0, price_usd=34.95, source="USCF Sales / House of Staunton listing"),
    "DGT 3000 (FIDE approved)": dict(long=166.0, short=114.0, h=65.0, price_usd=None, source="digitalgametechnology.com listing: housing 166 x 114 x 65 mm"),
    "compact generic (Gonetre-class, 5.51 x 3.43 x 1.97 in)": dict(long=140.0, short=87.0, h=50.0, price_usd=None, source="Amazon B0HKM74HXX listing dimensions"),
}
HALF = BW / 2 + GAP / 2                                  # board centre to the bar between boards (288 mm at 70 mm gaps)
CLOCK = dict(CLOCKS["DGT 3000 (FIDE approved)"], button_protrude=5.0, button_end_offset=32.0)   # design clock: the LARGEST common club clock, the DGT 3000 (the user owns clocks of unknown model); the DGT 1001 is the small case; buttons assumed 32 mm from each end (height not published: top surface + 5 mm)
PAN_TO_PLAYING = 100.0
Z_BAR_TOP = TH + BAR["h"]                                # 778.3
Z_BEAM_TOP = Z_BAR_TOP + 40.0                            # 818.3 (4080 lying flat)
Z_RAIL_TOP = Z_BEAM_TOP + 10.0
Z_BLOCK_TOP = Z_BEAM_TOP + 16.0                          # MGN15H: H = 16 from the rail bottom
Z_PLATE_TOP = Z_BLOCK_TOP + 6.0
MARGIN = (TL - (4 * BW + 3 * GAP)) / 2                   # 132.2 mm at each table end
BOARD_X = [MARGIN + BW / 2 + PITCH * i for i in range(4)]    # board centres on one table
GAP_X = [MARGIN + BW + GAP / 2 + PITCH * i for i in range(-1, 4)]   # 5 gap / end-region centres: 107.2 .. 2331.2 (board centre +-278)
S_RAIL, LB, T_PLATE = 40.0, 160.0, 6.0
CLOCK_Y0_R = 250.0                                       # R: the clock starts 250 mm from the near table edge (plate front edge at 220); centre = start + long/2
CLOCK_DY0_B = 90.0                                       # B: the clock starts 90 mm from the seam
SHELF_TOP = Z_BEAM_TOP - 20.0                            # chain shelf: the angle sits in the beam's near-face T-slot at mid height
CHAIN = dict(width=30.0, height=21.0)


def common(rec):
    rec["heights_z"] = dict(table_top=TH, strut_top=Z_BAR_TOP, beam_top=Z_BEAM_TOP, rail_top=Z_RAIL_TOP, block_top=Z_BLOCK_TOP, plate_top=Z_PLATE_TOP, base_height_above_table=round(Z_PLATE_TOP - TH, 1),
                            base_height_above_board_plane=round(Z_PLATE_TOP - TH - 20.0, 1), chain_shelf_top=SHELF_TOP, chain_top=SHELF_TOP + CHAIN["height"], plate_underside=Z_PLATE_TOP - T_PLATE)
    rec["clock_model"] = dict(recommended="DGT 3000 (design clock: the largest common club clock; smaller clocks fit too)", long=CLOCK["long"], short=CLOCK["short"], height=CLOCK["h"], rests_on="strut top (z=%.1f)" % Z_BAR_TOP, top_z=Z_BAR_TOP + CLOCK["h"], button_top_z=Z_BAR_TOP + CLOCK["h"] + CLOCK["button_protrude"],
                              buttons="two push buttons, %.0f mm in from each end of the long axis" % CLOCK["button_end_offset"], robot_button="the end nearer the robot", overhang_beyond_board_edge_mm=round(CLOCK["short"] / 2 - GAP / 2, 1),
                              alternatives=CLOCKS, note="design clock = DGT 3000 (114 mm wide): needs board gaps of at least 70 mm so its overhang over the 25 mm border stays out of the playing area; a DGT 1001 (60 mm wide) would fit 50 mm gaps")
    assert CLOCK["short"] / 2 - GAP / 2 <= BORDER - 3.0 + 1e-9, "the clock must not overhang into the playing area"
    rec["strut"] = dict(size_mm=[BAR["w"], BAR["h"]], profile="1-5/8 in 12 ga half-slot strut channel, slotted face up")
    rec["frame"] = __doc__.split("Frame (all variants):")[1].split("python")[0].strip()
    return rec


def build_R():
    rec = dict(variant="R", description="one row of 8 on two folding tables end to end; arm faces +Y (across the rails)")
    rec["tables"] = [dict(name=f"table_{'AB'[k]}", x0=k * TL, x1=(k + 1) * TL, y0=0.0, y1=TW, top_z=TH) for k in range(2)]
    pan_y = 160.0
    near_edge = pan_y + PAN_TO_PLAYING - BORDER                 # 235
    rec["boards"] = []
    for k in range(2):
        for i in range(4):
            cx = k * TL + BOARD_X[i]
            rec["boards"].append(dict(index=4 * k + i, centre_x=round(cx, 1), x_left=round(cx - BW / 2, 1), x_right=round(cx + BW / 2, 1), y_near=near_edge, y_far=near_edge + BW, top_z=TH + 20.0,
                                      square_mm=SQ, border_mm=BORDER, yaw_deg=0.0, near_rank="robot side"))
    stops = [b["centre_x"] for b in rec["boards"]]
    rec["carriage_stops"] = [dict(board=i, x=x, y=pan_y, base_yaw_deg=0.0, note="one stop per board, pan axis at the board centre") for i, x in enumerate(stops)]
    cross_x = [x + k * TL for k in range(2) for x in GAP_X]
    rec["cross_bars"] = [dict(x_centre=round(x, 1), y0=0.0, y1=TW, z0=TH, z1=Z_BAR_TOP, width=BAR["w"],
                              clamps=[dict(type="4 in C-clamp, screw down (under the table lip)", y=0.0), dict(type="4 in C-clamp, screw down", y=TW)], levelling_feet=[dict(y=60.0), dict(y=TW - 60.0)]) for x in cross_x]
    rec["beam"] = dict(profile="4080, 80 wide x 40 tall, flat", x0=40.0, x1=4840.0, y_centre=pan_y, y0=pan_y - 40, y1=pan_y + 40, z0=Z_BAR_TOP, z1=Z_BEAM_TOP, pieces_mm=[1500, 1500, 1500, 300], joints_x=[1540.0, 3040.0, 4540.0])
    r0 = stops[0] - 150.0
    rec["rails"] = dict(family="MGN15", lines=2, y=[pan_y - S_RAIL / 2, pan_y + S_RAIL / 2], x0=r0, x1=r0 + 4500.0, z0=Z_BEAM_TOP, z1=Z_RAIL_TOP, joints_x_line_a=[r0 + 1500, r0 + 3000], joints_x_line_b=[r0 + 750, r0 + 2250, r0 + 3750])
    rec["carriage"] = dict(plate="carriage_plate_across.stl (300 x 155 x 6)", plate_dx=[-150.0, 150.0], plate_y=[pan_y - 95.0, pan_y + 60.0], plate_z=[Z_BLOCK_TOP, Z_PLATE_TOP],
                           blocks=[dict(dx=sx * LB / 2, y=pan_y + sy * S_RAIL / 2, size_mm=[58.8, 32.0, 16.0]) for sx in (-1, 1) for sy in (-1, 1)], pan_axis=[0.0, pan_y], arm_yaw_deg=0.0,
                           motor=dict(dx=130.0, y_range=[pan_y + 6, pan_y + 54], type="NEMA17 on motor_mount.stl"), belt_y=pan_y, belt_z=Z_BEAM_TOP + 3.0, belt_slots_dx=[100.0, 130.0])
    xc = (4840.0 + 40.0) / 2
    rec["drag_chain"] = dict(size="15 x 30 mm inner, bend radius 28 mm, about 2.3 m (3 pieces)", mode="plan-view U-bend on an OFF-TABLE trough clamped to the near table edge",
                             trough=dict(y=[-115.0, -10.0], z_top=TH, note="aluminium channel or plywood shelf on two edge brackets (clamped to the table), outboard of the near-edge clamps"),
                             lane_moving=dict(y_centre=-35.0, thickness_mm=21.0), lane_fixed=dict(y_centre=-91.0, thickness_mm=21.0), chain_height_mm=37.0, fixed_end_x=xc,
                             moving_end="a bridge arm (flat bar) from the plate rear edge (y=65) at z=840, out over the near-edge clamps (top z=798), down to the moving lane at y=-35", note="chain stands 37 mm tall (the 30 mm width is vertical)")
    rec["end_switches"] = [dict(x=stops[0] - 170.0, y=pan_y - 40.0), dict(x=stops[-1] + 170.0, y=pan_y - 40.0)]
    rec["clocks"] = []
    for b in rec["boards"]:
        yc = CLOCK_Y0_R + CLOCK["long"] / 2
        bx = round(b["centre_x"] + HALF, 1)
        half = CLOCK["long"] / 2 - CLOCK["button_end_offset"]
        rec["clocks"].append(dict(board=b["index"], x=bx, y=yc, size_mm=[CLOCK["short"], CLOCK["long"], CLOCK["h"]], long_axis="Y", z0=Z_BAR_TOP, robot_button_xy=[bx, round(yc - half, 1)], opponent_button_xy=[bx, round(yc + half, 1)],
                                  pressed_from_stop=b["index"], note="clock on the strut to the board's +X side; the robot end is the end nearer the near table edge"))
    rec["ballast"] = "one 25 lb sandbag per table under the centre line; rubber pads under the legs"
    rec["clamps_total"] = 2 * len(cross_x)
    rec["stroke_mm"] = round(stops[-1] - stops[0], 1)
    # checks
    for x in cross_x:
        assert all(not (b["x_left"] - 1 < x + BAR["w"] / 2 and x - BAR["w"] / 2 < b["x_right"] + 1) for b in rec["boards"]), "a bar touches a board"
        assert not (TL - 15 < x < TL + 15)
    assert max(b - a for a, b in zip(cross_x, cross_x[1:])) <= 620.0 and rec["boards"][-1]["y_far"] <= TW
    assert all(abs(c["x"] - (rec["boards"][c["board"]]["centre_x"] + HALF)) < 1e-6 for c in rec["clocks"])
    return common(rec)


def build_B(single_rail=False):
    rec = dict(variant="B-" if single_rail else "B", description="two rows of 4 facing, tables side by side, rail on the seam y=762; arm faces ALONG the rail (+X), base yaw -2.5 deg balances the pan range; rows at pan about +92.5 (row 2) and -87.5 (row 1)")
    seam = TW
    rec["tables"] = [dict(name="table_row1", x0=0.0, x1=TL, y0=0.0, y1=TW, top_z=TH), dict(name="table_row2", x0=0.0, x1=TL, y0=TW, y1=2 * TW, top_z=TH)]
    rec["boards"] = []
    for row, sgn in ((1, -1), (2, +1)):
        near = seam + sgn * (PAN_TO_PLAYING - BORDER)
        for i, cx in enumerate(BOARD_X):
            y_a, y_b = (near, near + sgn * BW)
            rec["boards"].append(dict(row=row, index=i, centre_x=round(cx, 1), x_left=round(cx - BW / 2, 1), x_right=round(cx + BW / 2, 1), y_near=near, y_far=round(y_b, 1), top_z=TH + 20.0, square_mm=SQ, border_mm=BORDER,
                                      yaw_deg=90.0 if sgn > 0 else -90.0, files_along_rail="file a toward +X for row 2, toward -X for row 1 (mirror)"))
    # stops: file pairs (2 files per stop, 4 per board pair); each stop serves the board of row 1 and the board of row 2 at the same x
    off = [(3.5 - f) * SQ for f in range(8)]             # file offsets along +X for file a..h (row 2); row 1 mirrored
    pair_x = [(off[2 * j] + off[2 * j + 1]) / 2 for j in range(4)]    # +171, +57, -57, -171
    rec["carriage_stops"] = []
    for i, cx in enumerate(BOARD_X):
        for j, px in enumerate(pair_x):
            rec["carriage_stops"].append(dict(board_pair=i, stop=j, x=round(cx + px, 1), y=seam, base_yaw_deg=-2.5, files_row2=[chr(97 + 2 * j), chr(98 + 2 * j)], files_row1=[chr(104 - 2 * j), chr(103 - 2 * j)]))
    stops_x = [s["x"] for s in rec["carriage_stops"]]
    cross_x = list(GAP_X)
    rec["cross_bars"] = [dict(x_centre=round(x, 1), y0=0.0, y1=2 * TW, z0=TH, z1=Z_BAR_TOP, width=BAR["w"], length_mm=2 * TW,
                              clamps=[dict(type="4 in C-clamp, screw down (under the table lip)", y=0.0), dict(type="4 in C-clamp, screw down", y=2 * TW)] if not single_rail else [dict(type="4 in C-clamp, screw down", y=0.0)],
                              levelling_feet=[dict(y=60.0), dict(y=2 * TW - 60.0)]) for x in cross_x]
    bx0, bx1 = 60.0, 2380.0
    rec["beam"] = dict(profile="4080, 80 wide x 40 tall, flat, along X on the seam", x0=bx0, x1=bx1, y_centre=seam, y0=seam - 40, y1=seam + 40, z0=Z_BAR_TOP, z1=Z_BEAM_TOP, pieces_mm=[1500, 820], joints_x=[bx0 + 1500])
    r0 = stops_x[0] - 150.0
    lines = [seam] if single_rail else [seam - S_RAIL / 2, seam + S_RAIL / 2]
    rec["rails"] = dict(family="MGN15", lines=len(lines), y=lines, x0=r0, x1=r0 + 2300.0, z0=Z_BEAM_TOP, z1=Z_RAIL_TOP, pieces_mm=[1500, 800], joints_x_line_a=[r0 + 1500], joints_x_line_b=[r0 + 750])
    rec["carriage"] = dict(plate="carriage_plate_along.stl (300 x 110 x 6)", plate_dx=[-198.0, 102.0], plate_dy=[-55.0, 55.0], plate_z=[Z_BLOCK_TOP, Z_PLATE_TOP], pan_axis_in_plate_x=48.0,
                           blocks=[dict(dx=sx * LB / 2 - 48.0, dy=(0.0 if single_rail else sy * S_RAIL / 2), size_mm=[58.8, 32.0, 16.0]) for sx in (-1, 1) for sy in ((0,) if single_rail else (-1, 1))], arm_forward="+X rotated -2.5 deg",
                           motor=dict(dx=-125.0 - 48.0, type="NEMA17, at the plate's -X end"), belt_y=seam, belt_z=Z_BEAM_TOP + 3.0, belt_slots_dx=[-100.0 - 48.0, -130.0 - 48.0], note="the plate is 110 wide: clear of the boards (edges at 75 mm from the seam)")
    rec["drag_chain"] = dict(size="15 x 30 mm inner, bend radius 28 mm, about 1.3 m (2 pieces)", mode="VERTICAL-plane loop (pivot axes across the rail) on a shelf on the row-1 side of the beam, outside the 110 mm plate",
                             shelf=dict(y=[seam - 94.0, seam - 40.0], z_top=SHELF_TOP, note="40 x 54 mm angle or plate bolted in the beam side T-slot; the lane is 37 mm wide in plan"), lane_fixed_z=[SHELF_TOP, SHELF_TOP + 21.0], lane_moving_z=[SHELF_TOP + 56.0, SHELF_TOP + 77.0],
                             chain_y=[seam - 94.0, seam - 57.0], loop_top_z=SHELF_TOP + 77.0, fixed_end_x=(bx0 + bx1) / 2, moving_end="bracket on the plate edge (y=seam-55) at z=%.0f" % (Z_PLATE_TOP - T_PLATE),
                             note="OPEN: the loop top (z=%.0f) is above the plate underside and 17 mm beside the boards' playing area; the arm's lower links near the base may touch it (rail_clearance.py B models it)" % (SHELF_TOP + 77.0))
    rec["end_switches"] = [dict(x=stops_x[0] - 170.0, y=seam - 40.0), dict(x=stops_x[-1] + 170.0, y=seam - 40.0)]
    rec["clocks"] = []
    for b in rec["boards"]:
        sgn = 1 if b["row"] == 2 else -1
        cx = b["centre_x"] + HALF
        yc = seam + sgn * (CLOCK_DY0_B + CLOCK["long"] / 2)
        half = CLOCK["long"] / 2 - CLOCK["button_end_offset"]
        stop = min(stops_x, key=lambda s: abs(s - (b["centre_x"] + 171.0)))
        rec["clocks"].append(dict(board=f"row{b['row']}_{b['index']}", x=round(cx, 1), y=yc, size_mm=[CLOCK["short"], CLOCK["long"], CLOCK["h"]], long_axis="Y", z0=Z_BAR_TOP, robot_button_xy=[round(cx, 1), yc - sgn * half], opponent_button_xy=[round(cx, 1), yc + sgn * half],
                                  pressed_from_stop_x=stop, note="on the strut to the board's +X side; the robot end is the end nearer the seam"))
    rec["ballast"] = "none needed: the tables side by side weigh 36 kg over a 1.4 m leg span (tip SF about 6, sliding SF about 2 with rubber pads)"
    rec["clamps_total"] = sum(len(c["clamps"]) for c in rec["cross_bars"])
    rec["stroke_mm"] = round(max(stops_x) - min(stops_x), 1)
    for x in cross_x:
        assert all(not (b["x_left"] - 1 < x + BAR["w"] / 2 and x - BAR["w"] / 2 < b["x_right"] + 1) for b in rec["boards"]), "a bar touches a board"
    assert max(b["y_far"] for b in rec["boards"] if b["row"] == 2) <= 2 * TW and min(b["y_far"] for b in rec["boards"] if b["row"] == 1) >= 0
    return common(rec)


def build_Bwood():
    """B-wood: the user's own wooden table (2x4 frame, 3/4 in plywood top 48 x 96 in), two rows of 4 DIFFERENT boards facing, one 4080 beam flat on the centre line screwed into the top, two MGN15H rails in its slots (the V-wheel carriage was rejected:
    docs/SIMUL_RAIL.md 3f), carriage plate 300 x 110 x 6, base 62 mm above the table top, per-move stops (#220), clocks on the table in the gaps between boards."""
    TLW, TWW, THW = 2438.4, 1219.2, 737.0                          # 8 ft x 48 in sheet, top plane at 29 in
    seam = TWW / 2
    rec = dict(variant="B-wood", description="wooden table 96 x 48 in; two rows of 4 different boards facing; beam on the centre line; arm along the rail, base yaw -2.5 deg; stops per move from vision (BoardSurface), not fixed")
    TOPT = 12.0                                                         # recommended top: 15/32 in (12 mm) fir plywood sheet over a dense frame
    rec["table"] = dict(x0=0.0, x1=TLW, y0=0.0, y1=TWW, top_z=THW, top_thickness_mm=TOPT, top="15/32 in (12 mm) CDX plywood sheet, 4 x 8 ft (alternatives: 7/16 OSB, 3/4 plywood, or a 2x4 plank top: see `top_options`)",
                        frame="2x4 apron on edge (3.5 in deep) under the top: 2 long + 2 short; centre longitudinal stringer under the beam line; 7 cross rails (every 16 in); 4 legs 2x4 with corner braces", mass_kg_assumed=45,
                        top_options={"15/32 plywood": dict(thickness_mm=12, price_usd="25-34 (listing snapshots)"), "7/16 OSB": dict(thickness_mm=11, price_usd="11-15 (listing snapshots)"), "3/4 plywood": dict(thickness_mm=18, price_usd="65-71 (listing snapshots)"),
                                     "2x4 planks laid flat, 14 boards": dict(thickness_mm=38, price_usd="14 x 3.72; cupped, eased edges 3-6 mm gaps, ridges 1-2 mm: not for roll-up boards")})
    rec["frame_members_mm"] = dict(apron_long=[2438.4, 38, 89], apron_short=[1143.0, 38, 89], stringer=[2438.4, 38, 89], cross_rails=[1143.0, 38, 89], cross_rail_count=7, legs=[737.0 - TOPT, 38, 89],
                                   note="2x4 = 38 x 89 mm; legs 725 mm (top thickness 12 mm); aprons flush under the top (z %.0f-%.0f)" % (THW - TOPT - 89, THW - TOPT))
    # boards: (square mm, border mm, thickness mm, kind, colour)
    row1 = [(60, 25, 20, "wood", "walnut / maple"), (55, 25, 2, "roll-up vinyl", "green / cream"), (50, 30, 20, "wood", "black / grey"), (45, 20, 14, "hinged folding", "red / buff")]
    row2 = [(57, 25, 20, "wood", "brown / tan"), (53, 25, 5, "vinyl", "blue / white"), (48, 25, 20, "wood", "dark / light"), (40, 20, 3, "roll-up plastic", "black / white")]
    GAPC = 130.0                                                        # clear gap between boards, holds a DGT 3000 (114 mm)
    PAN_EDGE = 55.0                                                     # pan axis to the board's near edge (incl. border); plate half-width 55
    rec["boards"] = []
    clocks = []
    for ri, (row, sgn, x_start) in enumerate(((row1, -1, 38.0), (row2, +1, 70.0))):
        x = x_start
        for i, (sq, bd, th, kind, col) in enumerate(row):
            Bw = 8 * sq + 2 * bd
            y_near = seam + sgn * PAN_EDGE
            y_far = y_near + sgn * Bw
            cx = x + Bw / 2
            rec["boards"].append(dict(row=ri + 1, index=i, centre_x=round(cx, 1), x_left=round(x, 1), x_right=round(x + Bw, 1), y_near=y_near, y_far=round(y_far, 1), square_mm=sq, border_mm=bd, thickness_mm=th, kind=kind, colour=col,
                                      top_z=THW + th, yaw_deg=90.0 if sgn > 0 else -90.0, hinge_gap_mm=(2.0 if "hinged" in kind else 0.0), tilt_deg=(2.7 if "hinged" in kind else 0.0),
                                      pan_to_playing_edge_mm=PAN_EDGE + bd))
            ck = x + Bw + GAPC / 2
            clocks.append(dict(board=f"row{ri + 1}_{i}", x=round(ck, 1), y=seam + sgn * (90.0 + 83.0), size_mm=[114.0, 166.0, 65.0], z0=THW, long_axis="Y", robot_button_xy=[round(ck, 1), seam + sgn * (90.0 + 83.0 - 51.0)],
                               opponent_button_xy=[round(ck, 1), seam + sgn * (90.0 + 83.0 + 51.0)], note="DGT 3000 on the table in the gap to the board's +X side, robot end toward the beam; 8 mm clear each side"))
            x += Bw + GAPC
    rec["clocks"] = clocks
    z_beam_top = THW + 40.0
    rec["beam"] = dict(profile="4080 T-slot, flat (80 wide x 40 tall), screwed to the top", x0=60.0, x1=2440.0, y_centre=seam, y0=seam - 40, y1=seam + 40, z0=THW, z1=z_beam_top, pieces_mm=[1500, 900],
                       fastening="M6 bolts through the plywood from below into T-nuts in the beam's bottom slots, 8.5 mm holes, washers under the top, every 150 mm; plus a stringer under the beam line", bolts_x=[round(80 + 150 * i, 1) for i in range(16)])
    rec["rails"] = dict(family="MGN15", lines=2, y=[seam - S_RAIL / 2, seam + S_RAIL / 2], x0=60.0, x1=2400.0 + 100.0, z0=z_beam_top, z1=z_beam_top + 10.0, pieces_mm=[1500, 1000], joints_x_line_a=[1560.0], joints_x_line_b=[810.0])
    rec["carriage"] = dict(plate="carriage_plate_along.stl (300 x 110 x 6)", plate_dy=[-55.0, 55.0], plate_z=[z_beam_top + 16.0, z_beam_top + 22.0], base_height_above_table_mm=62.0, base_yaw_deg=-2.5, pan_axis_in_plate_x=48.0,
                           blocks=[dict(dx=sx * LB / 2 - 48.0, dy=sy * S_RAIL / 2, size_mm=[58.8, 32.0, 16.0]) for sx in (-1, 1) for sy in (-1, 1)], motor="NEMA17 at the plate's -X end")
    rec["stops"] = "none fixed: the carriage goes to the rail coordinate of each pick / place / clock square (continuous), from the vision-calibrated square positions"
    rec["carriage_travel_x"] = [round(min(b["x_left"] for b in rec["boards"]) + 20, 1), round(max(b["x_right"] for b in rec["boards"]) - 20, 1)]
    rec["cable_chain"] = dict(mode="underslung: a 12 mm slot in the top along the beam (y = seam+48) carries a tow pin from the plate to a 15 x 30 mm chain under the top, in the frame; cross rails notched where the chain passes (7 rails)", slot=dict(y=seam + 48, x=[60.0, 2440.0], width=12.0),
                              status="OPEN, untested: chain lane under the top needs the seven cross rails notched 100 x 50 mm")
    rec["fasteners_to_floor"] = "none: 60 kg table, rubber feet"
    rec["heights_z"] = dict(table_top=THW, beam_top=z_beam_top, rail_top=z_beam_top + 10, block_top=z_beam_top + 16, plate_top=z_beam_top + 22, base_height_above_table=62.0)
    for b in rec["boards"]:
        assert b["y_far"] > 0 - 1e-6 and b["y_far"] < TWW + 1e-6, "board outside the table"
    for row in (1, 2):
        bb = sorted([b for b in rec["boards"] if b["row"] == row], key=lambda b: b["x_left"])
        assert bb[-1]["x_right"] + GAPC <= TLW + 1e-6, f"row {row} too long for the clock gap at the end"
    rec["frame"] = "mm; X along the 8 ft side from the left end; Y across the 48 in width (seam = centre line y=609.6); Z up from the floor"
    return rec


def build_Bwood_lean():
    """B-wood LEAN (decision 2026-11-23): two 2040 V-slot beams on edge (20 wide x 40 tall) at seam +-45 mm screwed to the top, 12 Delrin V-wheels (8 on the top grooves, 4 pre-loaded on the beams' INNER faces
    as the hold-down), 300 x 110 x 12 plywood plate, STS3215 servo + 60T GT2 pulley + belt in the gap between the beams, cable loop through a slot under the table. Derived from build_Bwood (same table and boards)."""
    rec = build_Bwood()
    THW, TWW, TOPT = 737.0, 1219.2, 12.0
    seam = TWW / 2
    Y = 45.0                                                           # beam centre offset from the seam (beam faces at 35 and 55 mm; boards start at 55)
    zb = THW + 40.0                                                    # beam top (2040 on edge)
    rec["variant"] = "B-wood LEAN"
    rec["description"] = "wooden table 96 x 48 in; two 2040 V-slot beams on edge, V-wheel carriage (8 top wheels + 4 pre-loaded inner-face hold-down wheels), STS3215 servo and 60T GT2 belt, cable loop through a slot; decision 2026-11-23, wheels bench-tested first; fallback MGN15 (variant B-wood)"
    rec["frame_members_mm"].update(stringers=[[2438.4, 38, 89]] * 2, note="lean: TWO stringers on edge under the beam lines (y = seam +-45) instead of one; 2x4 = 38 x 89 mm; legs 725 mm; aprons flush under the top")
    rec["table"]["frame"] = "2x4 apron on edge under the top: 2 long + 2 short; TWO stringers under the beams (y=seam+-45); 7 cross rails (every 16 in, notched 100 x 50 where the cable loop passes); 4 legs with corner braces"
    rec["beams"] = [dict(profile="2040 V-slot, ON EDGE (20 wide x 40 tall)", y_centre=round(seam + sy * Y, 1), y0=round(seam + sy * Y - 10, 1), y1=round(seam + sy * Y + 10, 1), x0=60.0, x1=2440.0, z0=THW, z1=zb,
                         pieces_mm=([1000, 1000, 380] if sy < 0 else [380, 1000, 1000]), joints_x=([1060.0, 2060.0] if sy < 0 else [440.0, 1440.0]), joints_note="butt joints staggered between the two beams (at least 380 mm apart), joiner plates in the upper slot of the OUTER face, step under 0.05 mm", fastening="M5 bolts through the plywood from below into T-nuts in the bottom slot, every 150 mm, into the stringer line") for sy in (-1, 1)]
    rec.pop("beam", None)
    rec.pop("rails", None)
    wheels = []
    for sy in (-1, 1):
        for dx in (-120.0, -40.0, 40.0, 120.0):
            wheels.append(dict(kind="top", dx=dx, dy=sy * Y, axis="z", dia_mm=24.0, note="in the V-groove of the beam's top face"))
    for sy in (-1, 1):
        for dx in (-80.0, 80.0):
            wheels.append(dict(kind="hold-down", dx=dx, dy=sy * 25.0, axis="z", dia_mm=24.0, z_above_table_mm=20.0, note="on the beam's INNER face groove, between the beams, eccentric spacer sets the pre-load; hangs on a plate flange"))
    rec["carriage"] = dict(plate="plywood 300 x 110 x 12 (not printed)", plate_dy=[-55.0, 55.0], plate_z=[zb + 12.0, zb + 24.0], base_height_above_table_mm=64.0, base_yaw_deg=-2.5, pan_axis_in_plate_x=48.0, wheels=wheels,
                           flanges="two 2x4 or ply blocks 12 x 40 x 70 screwed under the plate in the gap between the beams, carry the 4 hold-down wheels",
                           drive=dict(servo="STS3215 12 V, on the plate's -X end, shaft down through the plate", pulley="GT2 60T (38.2 mm pitch dia) on a printed hub", idlers="2 x GT2 idler 20T on the plate", belt="GT2 6 mm, both ends anchored at the beam ends, runs in the gap at y=seam-20, z = beam top -8",
                                      homing="stall at the end of travel (no switches)"))
    rec["stops"] = "none fixed: the carriage goes to the rail coordinate of each pick / place / clock square (continuous), from the vision-calibrated square positions"
    rec["cable_chain"] = dict(mode="loose loop: the arm bus, wrist-camera USB and 12 V line leave the carriage through a 12 mm slot in the top at y = seam+22 and hang in a loop under the table (700 mm free), spiral wrap; NO drag chain, NO repeater",
                              slot=dict(y=seam + 22.0, x=[60.0, 2440.0], width=12.0), status="OPEN, untested: loop snagging and the cable flex life; seven cross rails notched 100 x 50 mm")
    rec["heights_z"] = dict(table_top=THW, beam_top=zb, plate_bottom=zb + 12.0, plate_top=zb + 24.0, base_height_above_table=64.0)
    rec["status"] = "PLAN. Phase 1 = wheel bench test (docs/SIMUL_RAIL.md 3h); nothing built; roll stiffness of the wheels unmeasured; fallback = MGN15H on the same beams (variant B-wood)."
    return rec


if __name__ == "__main__":
    for name, rec in (("layout_Bwood.json", build_Bwood()), ("layout_Bwood_lean.json", build_Bwood_lean()), ("layout_R_one_row.json", build_R()), ("layout_B_two_rows.json", build_B()), ("layout_Bminus_two_rows_one_rail.json", build_B(True))):
        (OUT / name).write_text(json.dumps(rec, indent=1))
        print(name, "base", rec["heights_z"]["base_height_above_table"], "clocks", len(rec["clocks"]))
