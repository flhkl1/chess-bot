"""Shared numbers for the build-package drawings. Every constant carries its source.
Sources: S7 = docs/SIMUL_TABLE_BUILD.md section 7 on origin/railctl-overhang (PR #512);
D = docs/SIMUL_RAIL_OPTION_D.md rev 2 (origin/main 3c9b3fa5); C = docs/SIMUL_RAIL_OPTION_C.md; CH = docs/SIMUL_CHARUCO.md (PR #482);
OP = hardware/simul_rail/manual/option_d_parts.py; PC = hardware/simul_rail/stl_d/parts_check_d.json; RS = ik_chess/rail_stops.py (PR #481)."""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Polygon, Circle, FancyArrowPatch
IN = 25.4
TOP_L, TOP_W = 3048.0, 1219.2                 # S7 7.1: 3048 x 1219 mm top
FRAME_L = 116.25 * IN                          # S7 7.1: frame 116-1/4 in
FRAME_W = 47.75 * IN                           # S7 7.1: 47-3/4 in
OV = (TOP_L - FRAME_L) / 2                     # derived: top overhangs the frame 47.6 mm each end
STUD_T, STUD_H = 1.5 * IN, 3.5 * IN            # a 2x4 on edge: 38.1 x 88.9 mm (nominal, derived)
SEAM = 12 * IN                                 # S7 7.1: 12 in strips, seams 12 in from each end
JOIST_C = [OV + 0.75 * IN] + [OV + (10.125 + 16 * k) * IN for k in range(7)] + [TOP_L - OV - 0.75 * IN]
# S7 7.1: 7 joists at 10-1/8 ... 106-1/8 in from the frame end (16 in pitch) + 2 end joists (centre 3/4 in from the frame end, derived)
JOIST_C = sorted(JOIST_C)
# (now read from the file below) TUBE_Y = 41.0
BOARD, GAP, NB = 508.0, 130.0, 4                # RS board_centres: 4 x 508 + 3 x 130
ROW = NB * BOARD + (NB - 1) * GAP
B0 = (TOP_L - ROW) / 2
# BOARD_C: read from the file below   # S7's 567.. are superseded: geometry file rev 11 has 586, 1224, 1862, 2500 (see check_geometry.py)
# (now read from the file below) NEAR = 78.0
SQ, BORDER = 57.0, (BOARD - 8 * 57.0) / 2       # 20 in board with 57 mm squares: border 26 mm (derived; SIMUL_TABLE_BUILD sec 2: margin +26.6 at the outer edge)
STOP = 30.0; TRUCK_HALF = 107.0                  # D / S7: stop 30 mm in; truck half length 107
# (now read from the file below) TRUCK_XS = (-72.2, 236.0)
# (now read from the file below) LIM_HI = 2750.0; LIM_LO = 134.2
# (now read from the file below) BELT_Z = 35.0
# (now read from the file below) ANCHOR_TOP = 41.0
# (now read from the file below) PLANK_L, PLANK_W = 525.0, 152.4
TRUCK_X = 75.0                                   # D: trucks at x = +-75
# (now read from the file below) PAN_OFF = 48.0
import os, json
CARRIAGE_REV = "5g"                              # the one hand-typed carriage rev label (audit 3 S6); the geometry rev is READ from the file
def layout_path():
    here = os.path.dirname(os.path.abspath(__file__))
    for p in (os.environ.get("LAYOUT", ""), os.path.join(here, "..", "..", "..", "hardware", "simul_rail", "layout_10ft_D.json")):
        if p and os.path.exists(p): return p
    raise SystemExit("layout_10ft_D.json not found: set LAYOUT=/path/to/layout_10ft_D.json (geom10's PR #594 file)")
_L = json.load(open(layout_path())); _P = _L["platform"]; _M = _P["mast"]
GEOM_REV = _L["rev"]
import hashlib
GEOM_SHA = hashlib.sha256(open(layout_path(), "rb").read()).hexdigest()
# Everything below is READ from the geometry file (audit 3 N7, main 12-09): the sheets draw these, check_geometry.py scans the sheet code for hand-typed copies of them.
TRUCK_XS = tuple(_P["truck_x"]); PLANK_X0, PLANK_X1 = _P["plank"]["x0"], _P["plank"]["x1"]; PLANK_L = PLANK_X1 - PLANK_X0; PLANK_W = _P["plank"]["y1"] - _P["plank"]["y0"]
PAN_OFF = _P["pan_axis_offset"]; TUBE_Y = _L["rail"]["tubes_y"][1]; TOP_L = _L["rail"]["tube_x1"]; BELT_Z = _P["belt_z_above_table"]; ANCHOR_TOP = _P["belt_anchor_posts"]["z"][1]
NEAR = -_L["boards"][0]["y_near"]; BOARD_C = [b["centre_x"] for b in _L["boards"][:4]]; LIM_LO, LIM_HI = _L["travel"]["platform_centre_x"]
SERVO_AXIS = tuple(_P["servo_cradle"]["servo_axis"]); CRADLE_X = (_P["servo_cradle"]["x0"], _P["servo_cradle"]["x1"]); CRADLE_Y = (_P["servo_cradle"]["y0"], _P["servo_cradle"]["y1"])
IDLER_X = tuple(i["x"] for i in _P["idlers"]); IDLER_Y = _P["idlers"][0]["y"]; IDLER_R = _P["idlers"][0]["r"]
LUG_FRONT_X = _P["lugs"]["front"]["x"]
PI_BOX = _M["pi_box"]; MAST_X = _M["post_x"]; HEAD = _M["camera_head"]; TOP_Z = _P["top_above_table"]; BELT_ANCHOR_X = tuple(_P["belt_anchor_x"]); KEEPOUT_R = _P["keepout_radius_about_pan_axis"]
REV_LABEL = "geometry rev %s (sha256 %s), carriage rev %s" % (GEOM_REV, GEOM_SHA[:8], CARRIAGE_REV)
# cable hole and loop (carriage rev 5g, main 12-09; guide section 5 step 6): agent's design values, hand-typed here until geom10's rev 13 holds them
CABLE_HOLE = (1625.0, 16.0, 22.0)                          # table frame x, y, diameter: OSB hole between the tubes, in the joist bay x 1543 to 1911, clear of the saddles at 1324 and 1724
LOOP_ENV = (-360.0, -259.0, -100.0, 100.0, 0.0, 200.0)     # platform frame, travels with the platform
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..") + os.sep
C_TABLE = (0.93, 0.86, 0.70); C_FR = (0.78, 0.62, 0.40); C_TUBE = (0.45, 0.50, 0.60); C_TRUCK = (0.15, 0.45, 0.85)
def new(w=20, h=10):
    fig = plt.figure(figsize=(w, h), dpi=100); return fig
def title(ax, s, size=17):
    pass
