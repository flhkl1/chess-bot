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
TUBE_Y = 41.0                                   # D rev 2: rails at y = +-41
BOARD, GAP, NB = 508.0, 130.0, 4                # RS board_centres: 4 x 508 + 3 x 130
ROW = NB * BOARD + (NB - 1) * GAP
B0 = (TOP_L - ROW) / 2
BOARD_C = [B0 + BOARD / 2 + i * (BOARD + GAP) for i in range(NB)]   # S7's 567.. are superseded: geometry file rev 11 has 586, 1224, 1862, 2500 (see check_geometry.py)
NEAR = 78.0                                     # geometry file rev 11: boards' near edge 78 mm from the rail line (was 75; the truck's outer wall is at 75)
SQ, BORDER = 57.0, (BOARD - 8 * 57.0) / 2       # 20 in board with 57 mm squares: border 26 mm (derived; SIMUL_TABLE_BUILD sec 2: margin +26.6 at the outer edge)
STOP = 30.0; TRUCK_HALF = 107.0                  # D / S7: stop 30 mm in; truck half length 107
TRUCK_XS = (-72.2, 236.0)                       # rev 5 (carriage_layout.py): trucks straddle the arm base; towers must not be under it
LIM_HI = 2750.0; LIM_LO = 134.2                   # rev 5: platform-centre travel 134.2 to 2750.0 (S7 / D rev 2 said 137 to 2911 with trucks at +-75)
BELT_Z = 35.0                                   # rev 5f: ONE belt z. Pulley belt-zone centre 8.7 below the plank underside (hub disc 5.2), idlers' middle 8.7 below, clamp pocket z 31.0..39.5 (centre 35.25), underside 43.7 at 18.3 mm ply
ANCHOR_TOP = 41.0                                # rev 5f: belt anchor post and cap top (underside 43.5 at the thickest ply I design to, 18.5 mm)
PLANK_L, PLANK_W = 525.0, 152.4                 # plank 525 x 152.4 (6 in rip, geometry rev 8), x -227..298
TRUCK_X = 75.0                                   # D: trucks at x = +-75
PAN_OFF = 48.0                                   # layout_Bwood_lean.json carriage.pan_axis_in_plate_x / #345: pan axis 48 mm ahead of the platform centre (NOT measured)
import os, json
CARRIAGE_REV = "5g"                              # the one hand-typed carriage rev label (audit 3 S6); the geometry rev is READ from the file
def layout_path():
    here = os.path.dirname(os.path.abspath(__file__))
    for p in (os.environ.get("LAYOUT", ""), os.path.join(here, "..", "..", "..", "hardware", "simul_rail", "layout_10ft_D.json")):
        if p and os.path.exists(p): return p
    raise SystemExit("layout_10ft_D.json not found: set LAYOUT=/path/to/layout_10ft_D.json (geom10's PR #594 file)")
GEOM_REV = json.load(open(layout_path()))["rev"]
REV_LABEL = "geometry rev %s, carriage rev %s" % (GEOM_REV, CARRIAGE_REV)
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..") + os.sep
C_TABLE = (0.93, 0.86, 0.70); C_FR = (0.78, 0.62, 0.40); C_TUBE = (0.45, 0.50, 0.60); C_TRUCK = (0.15, 0.45, 0.85)
def new(w=20, h=10):
    fig = plt.figure(figsize=(w, h), dpi=100); return fig
def title(ax, s, size=17):
    pass
