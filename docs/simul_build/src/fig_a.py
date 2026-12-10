"""Sheet A: whole system from above (panel A: top surface; panel B: frame plan; panel C: one rail seen from the side).
Boards, panels, slots, platform, travel come from geom10's canonical file (layout_10ft_D.json, field rev); the frame is table_layout.py (agent "table").
Run: python3 fig_a.py [path/to/layout_10ft_D.json]   (default: hardware/simul_rail/layout_10ft_D.json in the repo, else $LAYOUT)"""
import json, os, sys, textwrap
from common import *
from matplotlib.patches import Circle
import table_layout as TL
from matplotlib.patches import Polygon as MPoly
HERE = os.path.dirname(os.path.abspath(__file__))
cands = [sys.argv[1] if len(sys.argv) > 1 else "", os.environ.get("LAYOUT", ""), os.path.join(HERE, "..", "..", "..", "hardware", "simul_rail", "layout_10ft_D.json")]
LAY = next(json.load(open(p)) for p in cands if p and os.path.exists(p))
REV = LAY["rev"]
SADDLES = TL.SADDLE_X                                           # table agent's final positions (the file's own list is provisional until geom10 bumps the rev)
fig = new(24, 21)
gs = fig.add_gridspec(3, 1, height_ratios=[1.0, 1.0, 0.62], hspace=0.16, left=0.02, right=0.99, top=0.955, bottom=0.115)
def table_ax(ax, ylo=-760, yhi=700):
    ax.set_xlim(-200, TOP_L + 200); ax.set_ylim(ylo, yhi); ax.set_aspect("equal"); ax.axis("off")
# =============================================================== panel A: top surface
ax = fig.add_subplot(gs[0]); table_ax(ax)
ax.add_patch(Rectangle((0, -TOP_W/2), TOP_L, TOP_W, fc=C_TABLE, ec="k", lw=2))
for xs in (TL.SEAM*IN, TOP_L - TL.SEAM*IN):
    ax.plot([xs, xs], [-TOP_W/2, TOP_W/2], color=(0.55, 0.4, 0.2), lw=1.5, ls="--")
ax.add_patch(Rectangle((0, -NEAR), TOP_L, 2*NEAR, fc=(0.85, 0.80, 0.68), ec="none", zorder=1))
for b in LAY["boards"]:
    x0, y0 = b["x_left"], min(b["y_near"], b["y_far"]); w = 508.0
    ax.add_patch(Rectangle((x0, y0), w, w, fc=(0.96, 0.95, 0.90), ec="k", lw=1.2, zorder=2))
    sq, bd = b["square_mm"], b["border_mm"]
    for r in range(8):
        for c in range(8):
            if (r + c) % 2 == 0: ax.add_patch(Rectangle((x0 + bd + c*sq, y0 + bd + r*sq), sq, sq, fc=(0.55, 0.40, 0.28), ec="none", zorder=3))
    ax.text(b["centre_x"], b["centre_y"], b["id"], ha="center", va="center", fontsize=11, fontweight="bold", color="white", bbox=dict(fc=(0, 0, 0, 0.55), ec="none", pad=2), zorder=6)
for p in LAY["charuco"]["panels"]:
    ax.add_patch(Rectangle((p["x"] - p["w_x"]/2, p["y"] - p["l_y"]/2), p["w_x"], p["l_y"], fc="white", ec=(0.1, 0.5, 0.2), lw=2, zorder=4))
    ax.text(p["x"], p["y"], p["name"], ha="center", va="center", fontsize=10, color=(0.1, 0.5, 0.2), fontweight="bold", zorder=6)
for s in LAY["captured_slots"]["slots"]:
    ax.add_patch(Rectangle((s["x"] - s["pad_mm"]/2, s["y"] - s["pad_mm"]/2), s["pad_mm"], s["pad_mm"], fc=(0.8, 0.85, 0.95), ec=(0.2, 0.3, 0.6), lw=0.5, zorder=4))
for sgn in (+1, -1):
    y = sgn*TUBE_Y
    ax.add_patch(Rectangle((0, y - 11.7), TOP_L, 23.4, fc=C_TUBE, ec="k", lw=0.8, zorder=7))
    for sx in SADDLES: ax.add_patch(Rectangle((sx - 20, y - 6.5), 40, 13, fc=(0.9, 0.5, 0.1), ec="k", lw=0.5, zorder=8))
    for xs in (0, TOP_L - STOP): ax.add_patch(Rectangle((xs, y - 25), STOP, 50, fc=(0.2, 0.2, 0.25), ec="k", zorder=9))
ax.add_patch(Circle((CABLE_HOLE[0], CABLE_HOLE[1]), CABLE_HOLE[2], fc="r", ec="k", lw=0.8, zorder=10))
ax.annotate("cable hole 22 mm (x %.0f, y +%.0f)\nsupply under the table" % (CABLE_HOLE[0], CABLE_HOLE[1]), (CABLE_HOLE[0], CABLE_HOLE[1]), (CABLE_HOLE[0] + 80, 655), fontsize=7, color="r", zorder=12, arrowprops=dict(arrowstyle="-", color="r", lw=0.8))
P = LAY["platform"]; lo, hi = LAY["travel"]["platform_centre_x"]
for xc, col in ((lo, (0.1, 0.3, 0.8)), (hi, (0.8, 0.2, 0.1))):
    ax.add_patch(Rectangle((xc + P["plank"]["x0"], P["plank"]["y0"]), P["plank"]["x1"] - P["plank"]["x0"], P["plank"]["y1"] - P["plank"]["y0"], fc=(*col, 0.15), ec=col, lw=2.5, zorder=10))
    for dx in P["truck_x"]:
        for sgn in (+1, -1): ax.add_patch(Rectangle((xc + dx - 32, sgn*TUBE_Y - 17), 64, 34, fc="none", ec=col, lw=1.2, zorder=11))
    ax.plot([xc + P["pan_axis_offset"]], [0], marker="+", color=col, ms=14, mew=2, zorder=12)
ax.text(lo, -TOP_W/2 - 20, f"platform at the LEFT stop: centre x = {lo:.0f}, pan axis {LAY['travel']['pan_axis_x'][0]:.0f}", fontsize=10, color=(0.1, 0.3, 0.8), ha="left", va="top")
ax.text(hi, -TOP_W/2 - 20, f"platform at the RIGHT stop: centre x = {hi:.1f}, pan axis {LAY['travel']['pan_axis_x'][1]:.1f}", fontsize=10, color=(0.8, 0.2, 0.1), ha="right", va="top")
ax.text(1524, 0, "rail line y = 0: two EMT tubes at y = +-41, uncut, flush with both table ends; 8 saddles per tube at x = 124 + 400 k", ha="center", va="center", fontsize=10, bbox=dict(fc="white", ec="none", pad=1), zorder=13)
def dim(ax, x0, x1, y, txt, dy=14):
    ax.annotate("", xy=(x0, y), xytext=(x1, y), arrowprops=dict(arrowstyle="<->", lw=1)); ax.text((x0+x1)/2, y+dy, txt, ha="center", fontsize=10)
dim(ax, 0, TOP_L, TOP_W/2 + 60, "3048 (10 ft) top, 1219 (4 ft) wide; seams at x = 305 and 2743", dy=10)
ax.annotate("", xy=(TOP_L + 40, NEAR), xytext=(TOP_L + 40, 0), arrowprops=dict(arrowstyle="<->", lw=1)); ax.text(TOP_L + 50, 38, "78", fontsize=9, va="center")
# =============================================================== panel B: frame plan
ax = fig.add_subplot(gs[1]); table_ax(ax, -690, 690)
ax.add_patch(Rectangle((0, -TOP_W/2), TOP_L, TOP_W, fc="none", ec=(0.5, 0.5, 0.5), lw=1, ls=":"))
W = TL.WIDTH_IN*IN; rail_c = W/2 - TL.T*IN/2
for sgn in (+1, -1):
    ax.add_patch(Rectangle((0, sgn*rail_c - TL.T*IN/2), TOP_L, TL.T*IN, fc=C_FR, ec="k", lw=1))
    jx = (TL.JOINT_B if sgn > 0 else TL.JOINT)*IN                                      # staggered: rail B (+y) is turned end for end
    ax.add_patch(Rectangle((jx - TL.SISTER/2*IN, sgn*(rail_c + TL.T*IN) - TL.T*IN/2), TL.SISTER*IN, TL.T*IN, fc=(1, 0.85, 0.85), ec="r", lw=1.6, ls="--", zorder=5))
    ax.plot([jx, jx], [sgn*rail_c - 19, sgn*rail_c + 19], color="r", lw=2.5, zorder=6)
for c in TL.JC:
    ax.add_patch(Rectangle((c*IN - TL.T*IN/2, -W/2 + TL.T*IN), TL.T*IN, W - 2*TL.T*IN, fc=C_FR, ec="k", lw=0.9))
for sgn in (+1, -1):
    for k, (a, b) in enumerate(TL.BLOCKS):
        L = min(b - a, TL.BLOCK_STD if k not in (0, len(TL.BLOCKS) - 1) else b - a)
        ax.add_patch(Rectangle((a*IN, sgn*TUBE_Y - TL.T*IN/2), L*IN, TL.T*IN, fc=(0.88, 0.75, 0.50), ec="k", lw=0.8))
    for sx in SADDLES:
        for dx in (-TL.SCREW_DX, TL.SCREW_DX): ax.plot([sx + dx], [sgn*TUBE_Y], marker="o", ms=4, color=(0.9, 0.3, 0.1), zorder=9)
LEGS = [(TL.faces(TL.JC[1])[1], 1), (TL.faces(TL.JC[-2])[0] - TL.H, 1)]      # corner legs against the seam joists: x of the leg's low edge
legx = [TL.faces(TL.JC[1])[1], TL.faces(TL.JC[-2])[0] - TL.H, TL.faces(TL.JC[4])[1]]   # left corner, right corner, middle (against the middle joist's +x face)
for lx in legx:
    for sgn in (+1, -1):
        ax.add_patch(Rectangle((lx*IN, sgn*(rail_c - TL.T*IN/2 - TL.T*IN/2) - TL.T*IN/2), TL.H*IN, TL.T*IN, fc=(0.55, 0.35, 0.2), ec="k", zorder=7))
# across braces (flat on the seam joists' inner faces), along braces (flat on the rail faces): drawn as thin strips in plan
for sx_, jf in ((+1, TL.faces(TL.JC[1])[1]), (-1, TL.faces(TL.JC[-2])[0])):
    for sgn in (+1, -1):
        y_in = sgn*(rail_c - TL.T*IN)                                                   # leg's inner face
        ax.add_patch(Rectangle((jf*IN if sx_ > 0 else jf*IN - TL.T*IN, min(y_in - sgn*13.1*IN, y_in)), TL.T*IN, 13.1*IN, fc=(0.5, 0.8, 0.5), ec="k", lw=0.6, zorder=7))       # across brace
        lx = jf + (TL.H if sx_ > 0 else -TL.H)
        ax.add_patch(Rectangle(((lx if sx_ > 0 else lx - 10)*IN, sgn*(rail_c - TL.T*IN/2 - TL.T*IN/2) - TL.T*IN/2), 10*IN, TL.T*IN, fc=(0.35, 0.7, 0.35), ec="k", lw=0.6, zorder=7))  # along brace
for sgn in (+1, -1):                                                                        # across braces on the middle legs (against the middle joist's +x face)
    y_in = sgn*(rail_c - TL.T*IN); jf = TL.faces(TL.JC[4])[1]
    ax.add_patch(Rectangle((jf*IN, min(y_in - sgn*13.1*IN, y_in)), TL.T*IN, 13.1*IN, fc=(0.5, 0.8, 0.5), ec="k", lw=0.6, zorder=7))
for sgn in (+1, -1):
    for xs in (0, TOP_L - STOP): ax.add_patch(Rectangle((xs, sgn*TUBE_Y - 25), STOP, 50, fc=(0.2, 0.2, 0.25), ec="k", zorder=9))
def mark(n, x, y):
    ax.text(x, y, str(n), fontsize=12, fontweight="bold", ha="center", va="center", color="white", bbox=dict(boxstyle="circle", fc=(0.1, 0.1, 0.5), ec="none"), zorder=20)
mark(1, TL.JOINT_B*IN, rail_c + 95); mark(1, TL.JOINT*IN, -rail_c - 95); mark(2, TL.JC[3]*IN + 190, 330); mark(3, 1330, 120); mark(4, legx[2]*IN + 60, rail_c - 110); mark(5, legx[0]*IN + 120, rail_c - 250)
mark(6, TL.SEAM*IN, -330); mark(7, 19, 0)
for c, nm in ((TL.JC[1], "seam joist 12 in"), (TL.JC[-2], "seam joist 108 in")): ax.text(c*IN, -W/2 + 12, nm, rotation=90, fontsize=8, ha="center", va="bottom")
# =============================================================== panel C: one rail, side view (x along, z up)
ax = fig.add_subplot(gs[2]); ax.set_xlim(-200, TOP_L + 200); ax.set_ylim(-120, 800); ax.set_aspect("equal"); ax.axis("off")
zt = TL.Z_RAIL_TOP*IN; zb = TL.Z_RAIL_BOT*IN
ax.add_patch(Rectangle((0, -10), TOP_L, 10, fc=(0.7, 0.7, 0.7), ec="none"))                           # floor
ax.add_patch(Rectangle((0, zb), TOP_L, zt - zb, fc=C_FR, ec="k", lw=1))                                 # the rail (near rail)
ax.add_patch(Rectangle((0, zt), TOP_L, 0.4375*IN, fc=C_TABLE, ec="k", lw=1))                            # OSB
ax.add_patch(Rectangle(((TL.JOINT - 10.5)*IN, zb + 2), TL.SISTER*IN, zt - zb - 4, fc=(1, 0.85, 0.85, 0.55), ec="r", lw=1.5, ls="--", zorder=4)); ax.plot([TL.JOINT*IN]*2, [zb, zt], color="r", lw=3, zorder=5)
for c in TL.JC: ax.add_patch(Rectangle((c*IN - TL.T*IN/2, zb), TL.T*IN, zt - zb, fc="none", ec=(0.4, 0.3, 0.1), lw=0.8, ls=":"))
for lx in legx: ax.add_patch(Rectangle((lx*IN, 0), TL.H*IN, zt, fc=(0.55, 0.35, 0.2), ec="k", zorder=5))
for sx_, jf in ((+1, TL.faces(TL.JC[1])[1] + TL.H), (-1, TL.faces(TL.JC[-2])[0] - TL.H)):
    th = 55.0; r = affinity_rect = None
    import numpy as np
    from shapely import affinity
    from shapely.geometry import box as sb
    rect = affinity.rotate(sb(0, 0, TL.BRACE, TL.H), th if sx_ > 0 else 180 - th, origin=(0, 0))
    low = min(rect.exterior.coords, key=lambda c: c[1])                                       # mitre: sawn vertical through the lowest corner (audit 1 M3)
    rect = rect.intersection(sb(low[0], -50, 100, 100) if sx_ > 0 else sb(-100, -50, low[0], 100))
    rect = affinity.translate(rect, jf - rect.bounds[0] if sx_ > 0 else jf - rect.bounds[2], 14.9)
    ax.add_patch(MPoly([(x*IN, z*IN) for x, z in list(rect.exterior.coords)], fc=(0.35, 0.7, 0.35), ec="k", lw=0.8, zorder=6))
ax.text(1524, -45, "View from OUTSIDE the near rail: legs and braces are on its inner face (seen through); the sister board (pink) is on the outside. Floor to rail top 29-1/2 in, OSB 7/16 in on top, legs 29-1/2 in, joist ends dotted.", ha="center", va="top", fontsize=9)
# =============================================================== legend
leg = (f"Geometry file: layout_10ft_D.json rev {REV} (geom10, PR #594, {LAY['status']}). Boards, panels (green), captured slots (blue squares, 45 mm pads at 57 mm pitch in the end margins (332 mm left, 294 mm right)), platform and travel are read from it; the saddle x list (124 + 400 k, symmetric about 1524) is the table agent's and is now the file's too.\n"
       "PANEL A: grey tubes at y = +-41 with orange saddles, black end stops (x 0-30 and 3018-3048, each on an end joist). 20 in boards, 57 mm squares, near edge 78 mm from the rail line. Platform shown at both stops (trucks at the file's platform x; + = pan axis, offset 48 mm NOT measured).  PANEL B (frame, top removed, built upside down): the frame is 120 in, FLUSH with the top.  "
       "1 rail joints, STAGGERED: rail A (-y) 92-1/4 in board + 27-3/4 in piece, joint at 92-1/4; rail B (+y) turned end for end, joint at 27-3/4; each joint butted ON a joist moved 1/4 in to centre on it, with a 21 in sister board on the outside face (pink).  2 joists 44-3/4 in on edge, centres 12, 27-3/4, 44, 60, 76, 92-1/4, 108 in plus an end joist at each end (seams at 12 and 108 in lie on the seam joists).  "
       "3 stringer blocks, 8 per tube line (cut to the joist gaps: 6 interior 14-1/4 to 14-3/4 in + 2 end blocks of 9-3/4 in), one saddle per block, orange dots = the 32 saddle screws.  4 middle legs against the middle joist.  5 corner legs against the seam joists, with one across brace (flat on the joist face) and one along brace (flat on the rail face, 55 degrees, lower end mitred flat on the leg) per corner; the middle legs have an across brace.  6 top seams.  7 end joist under the stop.\n"
       "Sources: S7 7.1 (top, strips; its travel limits and frame length are superseded), table_layout.py (this sheet's frame numbers and the checks), geom10 file (rev above), carriage rev 5 (trucks, via the file), RS board_centres, CH (panels). Nothing here is built or tested.")
leg = "\n".join(textwrap.fill(par, 215) for par in leg.split("\n"))
fig.text(0.02, 0.005, leg, fontsize=10, va="bottom", ha="left")
fig.text(0.02, 0.965, f"A.  The 10 ft table from above (top surface), mm, to scale (geometry file rev {REV})", fontsize=16, fontweight="bold")
fig.text(0.02, 0.655, "B.  The frame under the top (top removed): nailed 2x4s on edge, 120 in long, flush with the top", fontsize=16, fontweight="bold")
fig.text(0.02, 0.31, "C.  The near rail seen from the side: legs, braces, rail joint", fontsize=16, fontweight="bold")
fig.savefig(OUT + "a_overview_plan.png", dpi=100)
print("wrote", OUT + "a_overview_plan.png")
