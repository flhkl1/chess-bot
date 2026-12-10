from common import *
import textwrap, math
import numpy as np
from matplotlib.patches import Arc
PX, PYC = SERVO_AXIS[0], SERVO_AXIS[1]                         # servo output axis (carriage_layout.py)
IA, IB, IY, IR = (IDLER_X[0], 8.0), (IDLER_X[1], 8.0), 8.0, 8.0
PR = 19.1
fig = new(22, 13)
ax = fig.add_axes([0.02, 0.60, 0.96, 0.36]); ax.set_aspect("equal"); ax.set_xlim(-400, 340); ax.set_ylim(-100, 100); ax.axis("off")
# plank and tubes
ax.add_patch(Rectangle((-227, -76.2), 525, 152.4, fc=(0.96, 0.90, 0.75), ec="k", lw=2.5))
for sgn in (1, -1):
    ax.add_patch(Rectangle((-400, sgn*TUBE_Y - 11.7), 660, 23.4, fc=(0.8, 0.83, 0.9), ec=(0.5, 0.5, 0.6), lw=1, ls="--", zorder=0))
# trucks, slots, holes
for dx in TRUCK_XS:
    for sgn in (1, -1):
        ax.add_patch(Rectangle((dx - 32, sgn*TUBE_Y - 34), 64, 68, fc="none", ec=C_TRUCK, lw=1.5, ls="--", zorder=2))
        w = 38
        ax.add_patch(Rectangle((dx - 33, sgn*TUBE_Y - w/2), 66, w, fc="white", ec="k", lw=2, zorder=3))
        for hy in (-27, 27):
            if sgn > 0: ax.add_patch(Circle((dx, sgn*TUBE_Y + hy), 2.9, fc="none", ec="k", lw=1.5, zorder=4))
            else: ax.add_patch(Rectangle((dx - 2.9, sgn*TUBE_Y + hy - 3.9), 5.8, 7.8, fc="none", ec="k", lw=1.5, zorder=4))
# arm base: stock base, capture frame, bosses, lugs, pan axis, keep-out
ax.add_patch(Rectangle((-13.2, -55.3), 87.0, 110.6, fc=(0.8, 0.8, 0.85, 0.6), ec=(0.3, 0.3, 0.4), lw=2, zorder=1))
ax.add_patch(Rectangle((-18.5, -60.6), 97.6, 121.2, fc="none", ec=(0.3, 0.3, 0.4), lw=1.2, ls="--", zorder=1))
for lx, ly in ((LUG_FRONT_X, 40), (LUG_FRONT_X, -40), (-23.2, 35), (-23.2, -35)):
    ax.add_patch(Circle((lx, ly), 9, fc=(0.9, 0.9, 0.5, 0.5), ec="k", lw=1, zorder=2))
    ax.plot([lx], [ly], marker="x", color="r", ms=11, mew=3, zorder=6)
ax.plot([48], [0], marker="+", color="b", ms=16, mew=2.5, zorder=6)
ax.add_patch(Circle((48, 0), 79.6, fc="none", ec=(0.7, 0.1, 0.1), lw=1.2, ls=":", zorder=1))
# drive: cradle on top, pulley and idlers under the plank (dashed), belt path
ax.add_patch(Circle((SERVO_AXIS[0], SERVO_AXIS[1]), 8, fc="none", ec="k", lw=1.2, ls="--", zorder=6))      # rev 5f: 16 mm plank bore for the servo output boss (placeholder, #400)
ax.add_patch(Rectangle((CRADLE_X[0], -29.1), 60, 48, fc=(0.9, 0.7, 0.7), ec="k", lw=1.5, zorder=4))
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
pts += [(IB[0], 0), (335, 0)]
wrap = math.degrees(abs(a2 - a3))
P = np.array(pts)
ax.plot(P[:, 0], P[:, 1], color=(0.0, 0.35, 0.8), lw=2.5, zorder=8)
ax.plot([-400, -225], [0, 0], color=(0.0, 0.35, 0.8), lw=2.5, ls=":", zorder=1)
# mast foot (T shape), post, box, head, cameras
ax.add_patch(Polygon([(-222, -55), (-176, -55), (-176, -16), (-118, -16), (-118, 16), (-176, 16), (-176, 55), (-222, 55)], fc=(0.75, 0.9, 0.75, 0.6), ec="k", lw=1.5, zorder=4))
for ix, iy in ((-207, 45), (-207, -45), (-165, 0), (-125, 0)):
    ax.plot([ix], [iy], marker="x", color="r", ms=10, mew=2.5, zorder=7)
ax.add_patch(Rectangle((PI_BOX['x0'], -63), 56, IDLER_X[0], fc=(0.7, 0.9, 0.7), ec="k", lw=1.2, ls="--", zorder=3))
ax.add_patch(Rectangle((-268.1, -26.25), 58.4, 52.5, fc=(1, 0.85, 0.6, 0.6), ec=(0.6, 0.3, 0), lw=1.5, zorder=4))   # DDR-60G-5 above the box (z 195 to 285), rev 5d
ax.add_patch(Rectangle((-234.7, -64), 25, CRADLE_X[0], fc="none", ec=(0.6, 0.3, 0), lw=1.5, ls="--", zorder=4))   # RSD-60G-5 alternative (Pi 5)
ax.add_patch(Rectangle((-209.7, -46), 7, 92, fc=(0.75, 0.9, 0.75), ec="k", lw=1.2, zorder=4))                      # its plate on the post rear face
ax.add_patch(Rectangle((PI_BOX['x1'], -12.7), 25.4, 25.4, fc=(0.5, 0.5, 0.5), ec="k", zorder=6))
ax.add_patch(Rectangle((-380, -90), 210, 180, fc="none", ec=(0.4, 0.4, 0.4), lw=1.2, ls="--", zorder=1))
ax.add_patch(Rectangle((LOOP_ENV[0], LOOP_ENV[2]), LOOP_ENV[1]-LOOP_ENV[0], LOOP_ENV[3]-LOOP_ENV[2], fc=(1.0, 0.85, 0.7, 0.4), ec=(0.8, 0.3, 0.0), lw=1.5, ls="-.", zorder=1))
ax.text(LOOP_ENV[0]+3, LOOP_ENV[2]-8, "14  cable loop envelope (r 100 or more, z 0 to 200)", fontsize=7, color=(0.8, 0.3, 0.0), va="top")
for sgn in (1, -1):
    ax.add_patch(Rectangle((-365, sgn*75 - 10), 165, 20, fc=(0.7, 0.7, 0.7, 0.8), ec="k", zorder=3))
    for cx in (-365, -215):
        ax.add_patch(Rectangle((cx - 15, sgn*75 - 15), 30, 30, fc=(0.1, 0.1, 0.1), ec="k", zorder=7))
ax.annotate("12 V pair out\n(cable loop)", xy=(-243, 0), xytext=(-300, 0), fontsize=10, ha="center", va="center", arrowprops=dict(arrowstyle="<-", lw=2, color=(0.6, 0.3, 0.0)), color=(0.6, 0.3, 0.0), bbox=dict(fc="white", ec="none", pad=1), zorder=9)
def num(k, x, y):
    ax.text(x, y, str(k), fontsize=12, fontweight="bold", ha="center", va="center", color="white", bbox=dict(boxstyle="circle", fc=(0.1, 0.1, 0.5), ec="none"), zorder=20)
num(1, 285, 62); num(2, TRUCK_XS[1], 41); num(3, TRUCK_XS[0], 41); num(4, 30, 8); num(5, SERVO_AXIS[0], 22); num(6, SERVO_AXIS[0], -33); num(7, IDLER_X[0], 20); num(8, MAST_X, -30); num(9, -192, 32); num(10, -232, -35); num(11, -150, -85); num(12, -300, 75 + 24)
ax.text(-395, -96, "platform frame: x along the rail, origin = pan axis - 48 (plank x -227 to 298); y across. Top view; things under the plank are dashed.", fontsize=11)
key = fig.add_axes([0.02, 0.02, 0.96, 0.56]); key.axis("off")
L = ["REV 5 (2026-12-08, agent's call, the user can override). Why the trucks moved: with trucks at x = +-75 a truck's towers (z 71, 9 mm above the plank) stand under the arm base and the base cannot sit flat at z 62; the top bearing reaches z 63.7, so no tower can be flush. Now the trucks straddle the base and the drive goes IN FRONT of it (rev 5), so the rear truck sits right behind the base and the pan-axis travel starts at 182 mm (reach10: board 0 needs 197 or less). THE ARM FACES +x at pan 0 (so101_long.xml): the base is drawn with its front (25.8 mm ahead of the pan axis) toward +x.",
"1  plank 525 x 152.4 x 18.3 (x -227 to 298). 2  FRONT truck centre x = 236.0 (towers 204 to 268, 6 mm beyond idler B). 3  REAR truck centre x = -72.2 (towers -104.2 to -40.2; slot edge 16 mm from the rear lug insert, 8 mm from the boss). Slots 66 long: 38 wide on BOTH rails (rev 5f: the support slot was 44 and ate its bolt slots), 5.8 round M5 holes at y = 41 +- 27 on the guide rail (+y), 5.8 x 7.8 slots (+-1 mm in y) on the support rail (-y); ligaments 5.1 and 4.1 mm (rule 4.0). Slot centres x = -72.2 and 236.0. Plank 525 x 152.4, x -227 to 298.",
"4  arm base: stock base 110.6 x 87 (x -13.2 to 73.8; 61.2 behind the axis, 25.8 ahead), printed capture frame (dashed, x -18.5 to 79.1, wall 5.3), four lug bosses R 9, lug holes red x: FRONT pair (78.8, +-40), REAR pair (-23.2, +-35) (base_frame_spec.json: 30.8 ahead of / 71.2 behind the axis). Owned M5x10 flanged inserts, flange recessed flush, screws M5 x 16. Blue + = pan axis x = 48 (a free design choice, -32 to +49). Dotted circle r 79.6: the spring-post path, 'keep it clear' (base_plate.png).",
"5  servo ID 7 cradle x 128 to 188, y -29.1 to 18.9 (printed, 48 wide) on top of the plank, IN FRONT of the base (rev 5: it is in the arm's forward sweep: reach10 must check the arm against it; keep it under 40 mm tall); its near edge is 80 mm from the pan axis, just outside the r 79.6 circle (0.4 mm). 6  60-tooth pulley under the plank on the servo axis (158, -5.1), flange r 21: 3.2 mm from the tube's inner edge. 7  idlers r 8 at (126, +8) and (190, +8) under the plank, each hung from ONE owned M5x10 insert from BELOW by an M5 x 25 bolt through a 14.2 mm printed sleeve (one per idler, runs the 11 mm idler bore). Belt (blue) wraps the pulley about %d degrees (10 teeth; A page 5.4 said about 150: this geometry does not give it)." % round(wrap),
"8  mast: 25.4 square x 1.2 steel tube, 632 long (the foot socket has a 3 mm floor, so the top stays at z 697), at x = -190 (front face -177.3: same as C's 27 mm arm clearance), in the printed T foot (green). 9  foot: 4 M5x10 inserts at (-207, +-45), (-165, 0), (-125, 0); the tongue (32 wide) runs between the slots (slot edge y +-22). 10  Pi, USB hub, bus board, fuses in a printed box (the 5 V converter does not fit it) strapped to the rear of the post at z 75 to 181 (dashed, x -258.7 to -202.7, y +-63, hangs 31.7 mm past the plank end). 13  the 5 V converter: DDR-60G-5 for a Pi 4 (orange, 52.5 wide x 58.4 deep from the plate, 90 tall at z 195 to 285, 216 g, on a printed plate, green, 92 x 7, 2 zip ties through 4 slots, with a printed TS35 rail) or RSD-60G-5 for a Pi 5 (dashed orange, 128 x 25, z 220 to 280, screwed to a 140 x 110 plate); above the Pi box behind the post, in the arm's rear dead zone (reach10 to confirm) and 160 mm above the belt (z 35). 11  the dark band y = 0: belt line, z about 35.",
"14  cable loop (dash-dot, x -360 to -259, y +-100, z 0 to 200; travels with the platform; the 22 mm cable hole is on sheet A at table x 1625, y +16; the supply is under the table, guide section 5 step 6). 12  camera head (dashed, one printed part 210 x 180) on top of the post: bars at y = +-75, cameras at x = -365 and -215, z about 703 (C keeps these positions: coverage unchanged). Belt anchors are NOT on the plank: a printed post on the end joist between the tubes at each table end (sheet A).",
"CLEARANCES (carriage_layout.py, at both travel limits): idler B to front tower 6.0; rear tower to boss 8.0; rear lug insert to slot edge 16.0; cradle to keep-out 0.4; pulley flange to tube 3.2; rear anchor bar base (x 2..28) to the truck face at the stop 2.0 (+-1 mm end-stop position; the PLANK overhangs the post by 93 mm there: its underside clears the post top, z 41, by 2.5 mm). Travel: platform centre 134.2 to 2750.0 (D rev 2: 137 to 2911); pan axis 182.2 to 2798.0 (D: 185 to 2959). NOT reach-checked: reach10 must confirm.",
"UNDER THE PLANK also: belt z 35.0 (not 25): the pulley hangs from the servo horn, hub disc 5.2 thick against the plank underside (rev 5f), idlers on 14.2 mm sleeves. Anything on the plank top is within 2 mm of the tubes below it only at y +-29 to +-53: inserts there stop inside the 18.3 plywood (10 mm long, pilot 12 deep)."]
y = 1.0
for l in L:
    w = textwrap.fill(l, 212); key.text(0, y, w, fontsize=10.5, va="top"); y -= 0.031*(w.count("\n") + 1) + 0.016
fig.text(0.02, 0.972, "C " + REV_LABEL + ".   Carriage from above: trucks straddle the arm base (facing +x); servo drive in front; mast and Pi in the rear", fontsize=17, fontweight="bold")
fig.text(0.02, 0.006, "Sources: D rev 2 + option_d_parts.py (truck, slots, holes), build_rail_parts.py / base_frame_spec.json (lugs, pan axis), base_plate.png (base 110.6 x 87, keep-out), C (mast, cameras, cradle), carriage_layout.py (all derived numbers). Nothing built.", fontsize=10)
fig.savefig(OUT + "c_carriage_plan.png", dpi=100)
