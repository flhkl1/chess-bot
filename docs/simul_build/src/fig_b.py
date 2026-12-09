from common import *
import math
# ============ b1: cross-section across the table at a board station (looking along +x), at a truck
fig = new(22, 15)
ax = fig.add_axes([0.02, 0.50, 0.62, 0.44]); ax.set_aspect("equal"); ax.set_xlim(-135, 135); ax.set_ylim(-125, 95); ax.axis("off")
ax.add_patch(Rectangle((-135, -11), 270, 11, fc=(0.85, 0.75, 0.55), ec="k"))          # OSB 7/16 = 11 mm
ax.text(-130, -5.5, "OSB top 11 (7/16 in); table top = z 0", fontsize=10, va="center")
for sgn in (1, -1):
    yc = sgn*TUBE_Y
    ax.add_patch(Rectangle((yc - 19.05, -11 - 88.9), 38.1, 88.9, fc=C_FR, ec="k"))       # stringer block 2x4 on edge, y 22..60
    ax.add_patch(Rectangle((yc - 6.5, 0), 13, 18.1, fc=(0.9, 0.5, 0.1), ec="k"))         # saddle web 13 wide, to z 18.1 (D figure)
    ax.add_patch(Circle((yc, 30), 11.7, fc=C_TUBE, ec="k", lw=1.5, zorder=3))
    # truck outline (D figure, relative to the tube axis)
    out = [(-34, 12), (-17, 12), (-17, 41), (17, 41), (17, 12), (34, 12), (34, -8), (32, -8), (32, -15.2), (24, -28), (-24, -28), (-32, -15.2), (-32, -8), (-34, -8)]
    ax.add_patch(Polygon([(yc + p[0], 30 + p[1]) for p in out], fc=(*C_TRUCK, 0.12), ec=C_TRUCK, lw=2.5, zorder=8))
    for deg in (90, 210, 330):
        th = math.radians(deg); ax.add_patch(Circle((yc + 22.7*math.cos(th), 30 + 22.7*math.sin(th)), 11, fc=(0.9, 0.9, 0.5), ec=(0.4, 0.4, 0.1), lw=1.2, zorder=7))
# plank
ax.add_patch(Rectangle((-76.2, 43.7), 152.4, 18.3, fc=(0.93, 0.82, 0.60), ec="k", lw=1.5, zorder=5))
for sgn, w in ((1, 38), (-1, 38)):
    ax.add_patch(Rectangle((sgn*TUBE_Y - w/2, 43.7), w, 18.3, fc="white", ec="k", lw=1, zorder=6, ls="--"))
# dims
def vdim(y, z0, z1, txt, side=1):
    ax.annotate("", xy=(y, z0), xytext=(y, z1), arrowprops=dict(arrowstyle="<->", lw=1)); ax.text(y + side*3, (z0 + z1)/2, txt, fontsize=10, va="center", ha="left" if side > 0 else "right")
vdim(-120, 0, 62, "62", -1); vdim(100, 0, 18.3, "tube bottom 18.3", 1); vdim(112, 43.7, 62, "18.3 ply", 1)
ax.text(-96, 26, "tube axis z = 30", fontsize=9, ha="right", va="center", bbox=dict(fc="white", ec="none", pad=1))
ax.plot([-135, -70], [62, 62], color="r", lw=0.8, ls=":")
ax.text(0, -70, "stringer blocks (2x4 on edge) under the tubes", fontsize=10, ha="center", va="center", bbox=dict(fc="white", ec="none", pad=1), zorder=8)
ax.text(0, 84, "NO arm base here: in rev 5 the trucks are outside the base footprint (sheet C)", fontsize=10, ha="center", va="center", color=(0.3, 0.3, 0.4))
ax.text(0, 52.8, "plank", fontsize=10, ha="center", va="center", zorder=9, bbox=dict(fc=(1, 1, 1, 0.7), ec="none", pad=0.5))
ax.text(0, -118, "SECTION 1 across the table at a truck (x = -72.2 or 236.0, looking along +x). Millimetres. Right rail = guide (round hole), left = support (bolt slot +-1 mm, rev 5f).", fontsize=11, ha="center", va="center")
def numr(n, x, y):
    ax.text(x, y, str(n), fontsize=12, fontweight="bold", ha="center", va="center", color="white", bbox=dict(boxstyle="circle", fc=(0.1, 0.1, 0.5), ec="none"), zorder=20)
numr(1, 41, 30); numr(2, 41, 8); numr(3, 41 + 23, 15); numr(4, 0, 30); numr(5, -75+8, 52.8) ; numr(7, -41, -30)
numr(8, 41, 30 + 22.7 + 0); 

# ---- second panel: section through the REAR lug row x = -23.2 (lugs at y = +-35)
ax2 = fig.add_axes([0.02, 0.06, 0.62, 0.40]); ax2.set_aspect("equal"); ax2.set_xlim(-135, 135); ax2.set_ylim(-22, 112); ax2.axis("off")
ax2.add_patch(Rectangle((-135, -9), 270, 9, fc=(0.85, 0.75, 0.55), ec="k"))
for sgn in (1, -1):
    ax2.add_patch(Circle((sgn*TUBE_Y, 30), 11.7, fc=C_TUBE, ec="k", lw=1.5, zorder=3))
ax2.add_patch(Rectangle((-76.2, 43.7), 152.4, 18.3, fc=(0.93, 0.82, 0.60), ec="k", lw=1.5, zorder=5))
ax2.add_patch(Rectangle((-55.3, 62), 110.6, 17.5, fc=(0.8, 0.8, 0.85), ec="k", hatch="//", zorder=5))     # base flange region, flat on z = 62
ax2.add_patch(Rectangle((-60.6, 62), 5.3, 14, fc=(0.7, 0.9, 0.7), ec="k", zorder=5)); ax2.add_patch(Rectangle((55.3, 62), 5.3, 14, fc=(0.7, 0.9, 0.7), ec="k", zorder=5))
for sgn in (1, -1):
    yl = sgn*35
    ax2.add_patch(Rectangle((yl - 9, 62), 18, 14, fc=(0.9, 0.9, 0.5, 0.8), ec="k", zorder=6))                  # lug boss R 9, 14 high
    ax2.add_patch(Rectangle((yl - 4, 62 - 10), 8, 10, fc=(0.55, 0.55, 0.6), ec="k", zorder=7))              # insert M5x10 recessed flush (z 52 to 62)
    ax2.add_patch(Rectangle((yl - 2.5, 62 - 10), 5, 10 + 9, fc="k", zorder=8))                              # screw shank into the insert; head in the 5 mm floor + counterbore
    ax2.add_patch(Rectangle((yl - 5.25, 62 + 5), 10.5, 9, fc="none", ec="k", lw=1, ls="--", zorder=8))      # counterbore for washer + head
    ax2.add_patch(Rectangle((yl - 4.2, 62 + 5), 8.4, 5, fc=(0.3, 0.3, 0.3), ec="k", zorder=9))              # M5 head
ax2.annotate("", xy=(-100, 43.7), xytext=(-100, 62), arrowprops=dict(arrowstyle="<->")); ax2.text(-98, 53, "18.3 ply", fontsize=10, va="center")
ax2.annotate("", xy=(100, 0), xytext=(100, 62), arrowprops=dict(arrowstyle="<->")); ax2.text(102, 31, "62: base sits FLAT on the plank here", fontsize=10, va="center")
ax2.annotate("", xy=(-41, 41.7), xytext=(-41, 43.7), arrowprops=dict(arrowstyle="<->", color="r")); ax2.text(-30, 41, "2 mm over the tube", fontsize=10, color="r", va="center", ha="left")
ax2.text(35, 97, "insert M5x10 (10 long, flange recessed flush),\nscrew M5 x 16 + washer, lug boss + 5 mm floor", fontsize=10, ha="center", va="center")
ax2.text(0, 86, "stock base 110.6 wide (hatched), printed frame wall (green), lug bosses (yellow): rear pair y = +-35 (x = -23.2), front pair y = +-40 (x = 78.8)", fontsize=9.5, ha="center")
ax2.text(0, 0, "", fontsize=1)
ax2.text(0, -14, "SECTION 2 through the REAR lug row x = -23.2 (looking along +x): the lug holes are over the tubes (y = +-35 and +-40 vs tube y 29 to 53)", fontsize=11, ha="center", va="top")
key = fig.add_axes([0.66, 0.06, 0.33, 0.88]); key.axis("off")
lines = ["1  EMT tube 3/4 in, OD 23.4, axis 30 above the table (D rev 2)",
 "2  saddle: 13 wide web, printed, screwed to the top through the OSB into a stringer block; the tube is bonded to it (D)",
 "3  truck body: 6 skate bearings (608) around the tube, rows 36 mm apart (D, OP)",
 "4  belt on the centre line y = 0, z 35.0 (rev 5f: pulley hub 5.2, idler spacer 3.2, one number); truck inner faces are 7 mm from it",
 "5  plank: 23/32 in plywood 18.3 thick; underside 2 mm over the tube top; tower slots 38 wide (both rails, rev 5f), 66 long",
 "7  stringer block: a 2x4 on edge under each tube line (S7 7.1); the trucks stand 2 mm above the OSB",
 "",
 "REV 5 RESULT, SECTION 2 (the base question). With D rev 2's trucks at x = +-75 the +75 truck's towers (z 71) are under the base: 9 mm proud, so the base cannot lie flat at 62, and the top bearing (z up to 63.7) means no tower can be flush. Rev 5 moves the trucks out of the base footprint, so the base lies flat on bare plank at 62 (arm faces +x: stock base x -13.2 to 73.8, frame x -18.5 to 79.1, lug bosses x -32.2 to 87.8).",
 "The lug holes ARE over the tubes: through-bolts with nuts under the plank cannot fit (2 mm). Use the owned M5x10 inserts (10 mm long, stop inside the 18.3 ply, 8.3 mm of wood below), flange recessed flush (measure the flange; counterbore it to the flange OD, depth = flange thickness), or the flange lifts the frame off 62. Pilot hole: kit typical 7.0 mm (NOT measured), 12 deep with a flag on the bit; test on an offcut of THIS plywood. Edge distance 16 mm or more to every edge and slot edge. Screw M5 x 16: 5 mm lug floor + at most 10 into the insert, and never more than 8 mm past it.",
 "Load: the arm's stall couple 29 N.m over lug spacing 75 to 102 mm gives about 190 to 390 N tension per lug pair, up to 194 N per lug; the print kit's own envelope for the hybrid frame is 530 N per bolt (ANTI_TIP.md). Pull test target: each insert holds 600 N for 1 minute (a 3:1 lever with a 20 kg load, or a luggage scale) with under 0.5 mm creep. If it fails: nuts recessed in 5 mm deep pockets in the plank underside (through-bolt M5 x 25, pocket 12 mm).",
 "Platform top = 62 above the table: 18.3 ply + 1.7 shim + 42 truck flange (D). Table height above the floor: 29-15/16 in (8 ft plan): legs 29-1/2 in (S7 7.1)."]
import textwrap
y = 0.99
for l in lines:
    w = textwrap.fill(l, 62); key.text(0, y, w, fontsize=10.5, va="top", color=("r" if l.startswith("REV 5") else "k")); y -= 0.0165*(w.count("\n") + 1) + 0.012
fig.text(0.02, 0.972, "B1 geometry rev 10, carriage rev 5f.   Cross-sections: at a truck, and through the arm base lugs", fontsize=17, fontweight="bold")
fig.text(0.02, 0.012, "Sources: D rev 2 (tube, truck outline, saddle, heights, plank, slots), option_d_figs.py, S7 7.1/7.2, build_rail_parts.py:148 and base_frame_spec.json (lugs), base_plate.png (base 110.6 x 87),\nbuild_base_frame.py (frame wall 5, boss R 9, floor 5), ATHYUTH kit table in SIMUL_RAIL_BUILD.md (insert sizes;\npilot sizes are typical values, not measured).", fontsize=10)
fig.savefig(OUT + "b1_cross_section.png", dpi=100)
