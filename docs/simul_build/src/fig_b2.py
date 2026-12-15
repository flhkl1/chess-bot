from common import *
import textwrap
fig = new(22, 13.5)
def parts(ax, zoom):
    ax.add_patch(Rectangle((-420, -12), 750, 12, fc=C_TABLE, ec="k"))
    ax.add_patch(Rectangle((-420, 18.3), 750, 23.4, fc=C_TUBE, ec="k", alpha=0.7))
    for dx in TRUCK_XS:
        ax.add_patch(Rectangle((dx - 32, 2), 64, 69, fc=(*C_TRUCK, 0.35), ec=C_TRUCK, lw=1.5, zorder=2))     # truck incl. tower to z 71
    ax.add_patch(Rectangle((-227, 43.7), 525, 18.3, fc=(0.93, 0.82, 0.60), ec="k", lw=1.5, zorder=4))
    ax.add_patch(Rectangle((-13.2, 62), 87.0, 17.5, fc=(0.8, 0.8, 0.85), ec="k", hatch="//", zorder=5))     # stock base flange region (17.5 high), flat on z = 62
    ax.add_patch(Rectangle((-18.5, 62), 97.6, 14, fc="none", ec=(0.3, 0.3, 0.4), ls="--", zorder=5))
    ax.add_patch(Rectangle((CRADLE_X[0], 62), 60, 21, fc=(0.9, 0.7, 0.7), ec="k", zorder=5))                       # cradle
    ax.add_patch(Rectangle((136, 83), 45.4, 19, fc=(0.85, 0.55, 0.55), ec="k", zorder=5))                  # servo body above the cradle (placeholder height)
    ax.add_patch(Rectangle((SERVO_AXIS[0] - 21, 31.7), 42, 12, fc=(0.4, 0.7, 1, 0.5), ec=(0.1, 0.3, 0.7), zorder=3))  # pulley, hub flush to the plank underside
    for ix in (IDLER_X[0], IDLER_X[1]):
        ax.add_patch(Rectangle((ix - 8, 30), 16, 12, fc=(0.4, 0.7, 1, 0.5), ec=(0.1, 0.3, 0.7), zorder=3))
    ax.plot([-420, 330], [35, 35], color=(0.1, 0.3, 0.7), lw=2, ls=":", zorder=6)
    ax.add_patch(Rectangle((-222, 62), 104, 6, fc=(0.75, 0.9, 0.75), ec="k", zorder=5))                    # T foot
    ax.add_patch(Rectangle((PI_BOX['x1'], 65), 25.4, 632 if not zoom else 180, fc=(0.6, 0.6, 0.6), ec="k", zorder=6))   # post
    ax.add_patch(Rectangle((PI_BOX['x0'], 75), 56, 106, fc=(0.7, 0.9, 0.7), ec="k", zorder=5))                      # Pi box
    ax.add_patch(Rectangle((-209.7, 210), 7, 60, fc=(0.75, 0.9, 0.75), ec="k", zorder=5))                      # DC mount plate (rev 5d)
    ax.add_patch(Rectangle((-234.7, 220), 25, 60, fc="none", ec=(0.6, 0.3, 0), lw=1.5, ls="--", zorder=5))                     # RSD-60G-5 alternative (Pi 5), 25 deep on its plate
    ax.add_patch(Rectangle((-268.1, 195), 58.4, 90, fc=(1, 0.85, 0.6), ec=(0.6, 0.3, 0), lw=1.5, zorder=5))     # DDR-60G-5 envelope (58.4 deep from the plate face), 216 g
    ax.add_patch(Rectangle((-110, 62), 0.1, 0.1))
    ax.plot([-31.6, -31.6], [62, 200 if not zoom else 160], color=(0.7, 0.1, 0.1), lw=1, ls=":"); ax.plot([127.6, 127.6], [62, 200 if not zoom else 160], color=(0.7, 0.1, 0.1), lw=1, ls=":")
ax = fig.add_axes([0.02, 0.10, 0.44, 0.84]); ax.set_aspect("equal"); ax.set_xlim(-640, 400); ax.set_ylim(-30, 760); ax.axis("off")
parts(ax, False)
ax.add_patch(Rectangle((-380, HEAD['z0']), 210, 6, fc=(0.5, 0.5, 0.5), ec="k", zorder=5))                         # camera head plate
for cx in (-365, -215):
    ax.add_patch(Rectangle((cx - 15, HEAD['z1']), 30, 25, fc=(0.1, 0.1, 0.1), ec="k", zorder=6))
ax.plot([48, 48], [62, 330], color="r", lw=1.5, ls="--"); ax.text(52, 335, "pan axis x = +48 (design choice)", color="r", fontsize=10)
ax.text(-100, 700, "z about 703: camera head (printed),\n4 cameras at x = -365 and -215", fontsize=10, va="center")
def vd(x, z0, z1, t, ha="left"):
    ax.annotate("", xy=(x, z0), xytext=(x, z1), arrowprops=dict(arrowstyle="<->", lw=1)); ax.text(x + (4 if ha == "left" else -4), (z0 + z1)/2, t, fontsize=10, va="center", ha=ha)
vd(-395, 0, 62, "62", "right"); vd(-395, 62, HEAD['z0'], "post 632 + foot 3 +\nhead 6 (top z 697+6)", "right")
ax.text(0, -22, "table top z = 0", fontsize=10, ha="center")
ax.text(-620, 600, "SIDE VIEW along the rail\n(x to the right).\nMillimetres, to scale.", fontsize=12, fontweight="bold", va="top")
def n(k, x, z):
    ax.text(x, z, str(k), fontsize=11, fontweight="bold", ha="center", va="center", color="white", bbox=dict(boxstyle="circle", fc=(0.1, 0.1, 0.5), ec="none"), zorder=20)
n(1, -72, 35); n(2, TRUCK_XS[1], 35); n(3, 0, 53); n(4, 30, 70); n(5, SERVO_AXIS[0], 110); n(6, SERVO_AXIS[0], 22); n(7, MAST_X, 400); n(8, -365, 745); n(9, -150, 78); n(10, -223, 125)
ax2 = fig.add_axes([0.48, 0.52, 0.51, 0.42]); ax2.set_aspect("equal"); ax2.set_xlim(-260, 330); ax2.set_ylim(-14, IDLER_X[1]); ax2.axis("off")
parts(ax2, True)
ax2.text(-240, 100, "post continues up", fontsize=9, rotation=90, va="center"); ax2.text(-20, 182, "ZOOM on the plank (same scale in x and z)", fontsize=11, fontweight="bold")
ax2.text(SERVO_AXIS[0], 8, "belt z 35.0", color=(0.1, 0.3, 0.7), fontsize=9, ha="center")
ax2.text(70, 82, "arm base flat on the plank at 62", fontsize=9, ha="center")
ax2.text(-29, 150, "r 79.6 keep-out", fontsize=8.5, color=(0.7, 0.1, 0.1), ha="left")
key = fig.add_axes([0.48, 0.04, 0.51, 0.46]); key.axis("off")
L = ["1, 2  trucks at x = -72.2 and 236.0 (64 long, towers to z 71); the base (3) is between them, on bare plank; the servo drive is in FRONT of the base. 3  plank 525 x 152.4 (x -227 to 298), z 43.7 to 62.",
"4  arm base: stock flange region hatched (17.5 high), frame wall dashed (14 high), x -13.2 to 73.8 (the arm faces +x, toward the right): flat on 62, no tower under it (rev 5). 9  printed T foot of the mast, 6 thick, with 4 M5x10 inserts.",
"5  servo ID 7 in its cradle (x 128 to 188, in front of the base: the arm sweeps over it: placeholder height), shaft down through the plank to the 60-tooth pulley (6) with its hub disc 5.2 thick against the underside: belt z 35.0 (rev 5f). Idlers at x 126 and 190. The dotted red verticals are the r 79.6 keep-out round the pan axis; the cradle's near edge is on it (0.4 mm).",
"7  mast: 25.4 square x 1.2 steel tube, 632 long (cut from a 3 ft stock length; the foot socket has a 3 mm floor, so the top stays at z 697), x = -190. 10  Pi, hub in a printed box on the post at z 75 to 181 (it hangs 31.7 mm past the plank end); 11  converter on a printed plate above the box: DDR-60G-5 (orange, Pi 4) or RSD-60G-5 (dashed, Pi 5). 8  cameras at x = -365 and -215, y = +-75, z about 703 on a printed head 6 thick with 20 mm ribs.",
"Mast stiffness (ESTIMATE; the 0.29 kg (DDR) or 0.39 kg (RSD) converter assembly moves it under 0.1 Hz, power_check.py): the tube alone is about 29 Hz with the head and box masses (C said 37 Hz with a rigid foot and no head). With the foot's own compliance (insert stiffness 0.6 N/um ASSUMED, no source) and the plank, about 15 Hz. Measure it with a tap test on the built mast. At 15 Hz and 3 percent damping the ring-down e-fold is 0.35 s (the guide's 10 Hz, 3 percent case: 0.5 s).",
"Clearance of the arm to the post: C's 27 mm (sweeps, #345, need 25) assumed a 25 x 25 post with its front face at x = -177: kept (front face -177.3). The box and the head are further back (x < -203) than anything C checked: reach10 should re-run with these boxes.",
"At the rear stop (frame origin c = 134.2 on the table, pan axis 182.2) the post stands at table x = -55.8 and the cameras at -230.8 and -80.8 (the head plate reaches -245.8): the camera head hangs 245.8 mm past the table end (head x0 = -380), the Pi box 124.5 mm, the DDR converter 133.9 mm: keep 260 mm clear. At the front stop the front truck face is on the stop and the plank front end is flush with the table end."]
y = 1.0
for l in L:
    w = textwrap.fill(l, 100); key.text(0, y, w, fontsize=10.5, va="top"); y -= 0.0385*(w.count("\n") + 1) + 0.012
fig.text(0.02, 0.965, "B2 " + REV_LABEL + ".   Side view of the platform with mast, cameras, Pi, drive", fontsize=17, fontweight="bold")
fig.text(0.02, 0.012, "Sources: D rev 2 (heights, trucks, plank), C (mast, cameras), carriage_layout.py (positions), layout_Bwood_lean.json (pan axis 48). Platform frame: origin = pan axis - 48; plank x -227 to 298. Servo and cradle heights are placeholders (#400).", fontsize=10.5)
fig.savefig(OUT + "b2_side_view.png", dpi=100)
