from common import *
import textwrap, math
import numpy as np
from matplotlib.patches import Arc
PX, PYC = -62.0, -5.1                         # servo output axis (carriage_layout.py)
IA, IB, IY, IR = (-94.0, 8.0), (-30.0, 8.0), 8.0, 8.0
PR = 19.1
fig = new(22, 13)
ax = fig.add_axes([0.02, 0.60, 0.96, 0.36]); ax.set_aspect("equal"); ax.set_xlim(-400, 262); ax.set_ylim(-100, 100); ax.axis("off")
# plank and tubes
ax.add_patch(Rectangle((-225, -75), 450, 150, fc=(0.96, 0.90, 0.75), ec="k", lw=2.5))
for sgn in (1, -1):
    ax.add_patch(Rectangle((-400, sgn*TUBE_Y - 11.7), 660, 23.4, fc=(0.8, 0.83, 0.9), ec=(0.5, 0.5, 0.6), lw=1, ls="--", zorder=0))
# trucks, slots, holes
for dx in TRUCK_XS:
    for sgn in (1, -1):
        ax.add_patch(Rectangle((dx - 32, sgn*TUBE_Y - 34), 64, 68, fc="none", ec=C_TRUCK, lw=1.5, ls="--", zorder=2))
        w = 38 if sgn > 0 else 44
        ax.add_patch(Rectangle((dx - 33, sgn*TUBE_Y - w/2), 66, w, fc="white", ec="k", lw=2, zorder=3))
        for hy in (-27, 27):
            if sgn > 0: ax.add_patch(Circle((dx, sgn*TUBE_Y + hy), 2.75, fc="none", ec="k", lw=1.5, zorder=4))
            else: ax.add_patch(Rectangle((dx - 2.75, sgn*TUBE_Y + hy - 5), 5.5, 10, fc="none", ec="k", lw=1.5, zorder=4))
# arm base: stock base, capture frame, bosses, lugs, pan axis, keep-out
ax.add_patch(Rectangle((22.2, -55.3), 87.0, 110.6, fc=(0.8, 0.8, 0.85, 0.6), ec=(0.3, 0.3, 0.4), lw=2, zorder=1))
ax.add_patch(Rectangle((16.9, -60.6), 97.6, 121.2, fc="none", ec=(0.3, 0.3, 0.4), lw=1.2, ls="--", zorder=1))
for lx, ly in ((17.2, 40), (17.2, -40), (119.2, 35), (119.2, -35)):
    ax.add_patch(Circle((lx, ly), 9, fc=(0.9, 0.9, 0.5, 0.5), ec="k", lw=1, zorder=2))
    ax.plot([lx], [ly], marker="x", color="r", ms=11, mew=3, zorder=6)
ax.plot([48], [0], marker="+", color="b", ms=16, mew=2.5, zorder=6)
ax.add_patch(Circle((48, 0), 79.6, fc="none", ec=(0.7, 0.1, 0.1), lw=1.2, ls=":", zorder=1))
# drive: cradle on top, pulley and idlers under the plank (dashed), belt path
ax.add_patch(Rectangle((-92, -24), 60, 38, fc=(0.9, 0.7, 0.7), ec="k", lw=1.5, zorder=4))
ax.plot([PX], [PYC], marker="o", color="k", ms=7, zorder=7)
ax.add_patch(Circle((PX, PYC), 21, fc=(0.4, 0.7, 1, 0.12), ec=(0.1, 0.3, 0.7), lw=1.5, ls="--", zorder=5))
for c in (IA, IB):
    ax.add_patch(Circle(c, IR, fc=(0.4, 0.7, 1, 0.3), ec=(0.1, 0.3, 0.7), lw=1.5, ls="--", zorder=5))
def tang(c1, r1, c2, r2):
    d = np.array(c2) - np.array(c1); D = np.hypot(*d); a0 = math.atan2(d[1], d[0]); th = math.acos((r1 + r2)/D)
    best = None
    for s in (1, -1):
        n = np.array([math.cos(a0 + s*th), math.sin(a0 + s*th)])
        if best is None or n[1] < best[1]: best = n
    n = best
    return np.array(c1) + r1*n, np.array(c2) - r2*n, n
t1, t2, nA = tang(IA, IR, (PX, PYC), PR)
t3, t4, nB = tang(IB, IR, (PX, PYC), PR)
pts = [(-230, 0), (IA[0], 0)]
angA0 = -math.pi/2; angA1 = math.atan2(nA[1], nA[0])
pts += [(IA[0] + IR*math.cos(a), IA[1] + IR*math.sin(a)) for a in np.linspace(angA0, angA1, 12)]
a2 = math.atan2((t2 - np.array((PX, PYC)))[1], (t2 - np.array((PX, PYC)))[0]); a3 = math.atan2((t4 - np.array((PX, PYC)))[1], (t4 - np.array((PX, PYC)))[0])
if a3 > a2: a3 -= 2*math.pi
pts += [(PX + PR*math.cos(a), PYC + PR*math.sin(a)) for a in np.linspace(a2, a3, 40)]
angB0 = math.atan2(nB[1], nB[0]);
pts += [(IB[0] + IR*math.cos(a), IB[1] + IR*math.sin(a)) for a in np.linspace(angB0, -math.pi/2, 12)]
pts += [(IB[0], 0), (-5, 0)]
wrap = math.degrees(abs(a2 - a3))
P = np.array(pts)
ax.plot(P[:, 0], P[:, 1], color=(0.0, 0.35, 0.8), lw=2.5, zorder=8)
ax.plot([-5, 100], [0, 0], color=(0.0, 0.35, 0.8), lw=2.5, ls=":", zorder=1); ax.plot([-400, -225], [0, 0], color=(0.0, 0.35, 0.8), lw=2.5, ls=":", zorder=1)
# mast foot (T shape), post, box, head, cameras
ax.add_patch(Polygon([(-222, -55), (-176, -55), (-176, -16), (-118, -16), (-118, 16), (-176, 16), (-176, 55), (-222, 55)], fc=(0.75, 0.9, 0.75, 0.6), ec="k", lw=1.5, zorder=4))
for ix, iy in ((-207, 45), (-207, -45), (-165, 0), (-125, 0)):
    ax.plot([ix], [iy], marker="x", color="r", ms=10, mew=2.5, zorder=7)
ax.add_patch(Rectangle((-243, -55), 40, 110, fc=(0.7, 0.9, 0.7), ec="k", lw=1.2, ls="--", zorder=3))
ax.add_patch(Rectangle((-202.7, -12.7), 25.4, 25.4, fc=(0.5, 0.5, 0.5), ec="k", zorder=6))
ax.add_patch(Rectangle((-380, -90), 210, 180, fc="none", ec=(0.4, 0.4, 0.4), lw=1.2, ls="--", zorder=1))
for sgn in (1, -1):
    ax.add_patch(Rectangle((-365, sgn*75 - 10), 165, 20, fc=(0.7, 0.7, 0.7, 0.8), ec="k", zorder=3))
    for cx in (-365, -215):
        ax.add_patch(Rectangle((cx - 15, sgn*75 - 15), 30, 30, fc=(0.1, 0.1, 0.1), ec="k", zorder=7))
ax.annotate("12 V pair out\n(cable loop)", xy=(-243, 0), xytext=(-300, 0), fontsize=10, ha="center", va="center", arrowprops=dict(arrowstyle="<-", lw=2, color=(0.6, 0.3, 0.0)), color=(0.6, 0.3, 0.0), bbox=dict(fc="white", ec="none", pad=1), zorder=9)
def num(k, x, y):
    ax.text(x, y, str(k), fontsize=12, fontweight="bold", ha="center", va="center", color="white", bbox=dict(boxstyle="circle", fc=(0.1, 0.1, 0.5), ec="none"), zorder=20)
num(1, 215, 62); num(2, 166.2, 41 + 0); num(3, -140, 41); num(4, 68, 8); num(5, -62, 22); num(6, -62, -33); num(7, -94, 20); num(8, -190, -30); num(9, -192, 32); num(10, -232, -35); num(11, -150, -85); num(12, -300, 75 + 24)
ax.text(-395, -96, "platform frame: x along the rail, plank centre = 0; y across. Top view; things under the plank are dashed.", fontsize=11)
key = fig.add_axes([0.02, 0.02, 0.96, 0.56]); key.axis("off")
L = ["REV 3 (2026-12-08, agent's call, the user can override). Why the trucks moved: with trucks at x = +-75 the +75 truck's two towers (z 71, 9 mm above the plank) stand under the arm base (x 22 to 109) and the base cannot sit flat at z 62; the top bearing reaches z 63.7, so no tower can be flush. Now the trucks straddle the base: towers x -172 to -108 and 134 to 198, 6 mm clear of the lug bosses (x 8.2 to 128.2).",
"1  plank 450 x 150 x 18.3. 2  FRONT truck centre x = 166.2 (towers 134 to 198). 3  REAR truck centre x = -140 (towers -172 to -108). Slots 66 long: 38 wide on the guide rail (+y, round M5 holes at y = 41 +- 27), 44 wide on the support rail (-y, M5 slots 5.5 x 10 along y). Slot centres x = -140 and 166.2.",
"4  arm base: stock base 110.6 x 87 (x 22.2 to 109.2), printed capture frame (dashed, wall 5.3), four lug bosses R 9, lug holes red x at (17.2, +-40) and (119.2, +-35) (NOT +-40 for all four: build_rail_parts.py:148). Owned M5x10 flanged inserts, flange recessed flush, screws M5 x 16. Blue + = pan axis x = 48 (NOT measured). Dotted circle r 79.6: the spring-post path, 'keep it clear' (base_plate.png).",
"5  servo ID 7 cradle x -92 to -32, y -24 to 14 on top of the plank; its near edge is 80 mm from the pan axis, just outside the r 79.6 circle (0.4 mm: if the post turns out to be high enough, the cradle can move 25 mm closer). 6  60-tooth pulley under the plank on the servo axis (-62, -5.1), flange r 21: 3.2 mm from the tube's inner edge. 7  idlers r 8 at (-94, +8) and (-30, +8) under the plank, on 2 printed brackets each held by 2 owned M5x10 inserts screwed in from BELOW. Belt (blue) wraps the pulley about %d degrees (10 teeth; A page 5.4 said about 150: this geometry does not give it)." % round(wrap),
"8  mast: 25.4 square x 1.2 steel tube, 635 long, at x = -190 (front face -177.3: same as C's 27 mm arm clearance), in the printed T foot (green). 9  foot: 4 M5x10 inserts at (-207, +-45), (-165, 0), (-125, 0); the tongue (32 wide) runs between the slots (slot edge y +-19). 10  Pi, USB hub, 5 V buck, fuse in a printed box strapped to the rear of the post at z 75 to 175 (dashed, x -243 to -203, hangs 18 mm past the plank end). 11  the dark band y = 0: belt line, z about 35.",
"12  camera head (dashed, one printed part 210 x 180) on top of the post: bars at y = +-75, cameras at x = -365 and -215, z about 703 (C keeps these positions: coverage unchanged). Belt anchors are NOT on the plank: a bar across the two end stops at each table end (sheet A).",
"CLEARANCES (carriage_layout.py, at both travel limits): tower to idler A 6.0; tower to boss 6.0; cradle to keep-out 0.4; pulley flange to tube 3.2; rear anchor bar to truck face at the stop 5.0. Travel: platform centre 202 to 2819.8 (D rev 2: 137 to 2911); pan axis 250 to 2867.8 (D: 185 to 2959). NOT reach-checked: reach10 must confirm.",
"UNDER THE PLANK also: belt z about 35 (not 25): the pulley hangs from the servo horn with no spacer, hub flush to the plank underside. Anything on the plank top is within 2 mm of the tubes below it only at y +-29 to +-53: inserts there stop inside the 18.3 plywood (10 mm long, pilot 12 deep)."]
y = 1.0
for l in L:
    w = textwrap.fill(l, 212); key.text(0, y, w, fontsize=10.5, va="top"); y -= 0.031*(w.count("\n") + 1) + 0.016
fig.text(0.02, 0.972, "C rev 3.  Carriage from above: trucks straddle the arm base; servo, mast and Pi in the rear", fontsize=17, fontweight="bold")
fig.text(0.02, 0.006, "Sources: D rev 2 + option_d_parts.py (truck, slots, holes), build_rail_parts.py / base_frame_spec.json (lugs, pan axis), base_plate.png (base 110.6 x 87, keep-out), C (mast, cameras, cradle), carriage_layout.py (all derived numbers). Nothing built.", fontsize=10)
fig.savefig(OUT + "c_carriage_plan.png", dpi=100)
