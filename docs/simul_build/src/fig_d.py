from common import *
import textwrap
fig = new(22, 13)
ax = fig.add_axes([0.01, 0.42, 0.98, 0.52]); ax.set_xlim(0, 110); ax.set_ylim(0, 60); ax.axis("off")
RED = (0.8, 0.1, 0.1); BLU = (0.1, 0.3, 0.8); ORG = (0.95, 0.55, 0.0)
def box(x, y, w, h, t, fc="white", ec="k", fs=10.5, lw=1.8, ls="-", bold=False):
    ax.add_patch(Rectangle((x, y), w, h, fc=fc, ec=ec, lw=lw, ls=ls, zorder=2)); ax.text(x + w/2, y + h/2, t, ha="center", va="center", fontsize=fs, zorder=3, fontweight="bold" if bold else "normal")
def tag(x, y, t, w=15):
    ax.text(x, y, t, fontsize=9, color="white", ha="center", va="center", fontweight="bold", bbox=dict(fc=ORG, ec="none", pad=2), zorder=6)
def arr(p, q, col, lab=None, lw=2.5, lx=0, ly=0, fs=10, ls="-"):
    ax.add_patch(FancyArrowPatch(p, q, arrowstyle="-|>", mutation_scale=18, color=col, lw=lw, zorder=4, linestyle=ls))
    if lab: ax.text((p[0] + q[0])/2 + lx, (p[1] + q[1])/2 + ly, lab, fontsize=fs, color=col, ha="center", va="center", bbox=dict(fc="white", ec="none", pad=1), zorder=5)
ax.add_patch(Rectangle((1, 2), 24, 56, fc=(0.95, 0.95, 0.95), ec="k", lw=1, ls="--")); ax.text(13, 56.5, "OFF THE PLATFORM", ha="center", fontsize=11, fontweight="bold")
ax.add_patch(Rectangle((28, 2), 14, 56, fc=(1.0, 0.97, 0.9), ec="k", lw=1, ls="--")); ax.text(35, 56.5, "CABLE LOOP", ha="center", fontsize=11, fontweight="bold")
ax.add_patch(Rectangle((45, 2), 64, 56, fc=(0.93, 0.96, 1.0), ec="k", lw=1, ls="--")); ax.text(77, 56.5, "ON THE PLATFORM (the Pi box on the mast, and the arm)", ha="center", fontsize=11, fontweight="bold")
box(3, 40, 20, 10, "ONE 12 V supply 29 A\nMean Well LRS-350-12\n($32 read; CHECK stock)\n+ F1 20 A blade fuse\nat the supply end", bold=True, fs=10);
box(3, 24, 20, 8, "optional e-stop (not in the\nfirst build): F2 + F3 branches only", fc=(0.97, 0.97, 0.97), fs=9.5, ls="--")
box(3, 8, 20, 8, "laptop / router\n(Wi-Fi 5 GHz only)", fs=10)
box(30, 38, 10, 12, "14 AWG (2.08 mm2)\npair, 4.57 m each\nway (15 ft),\nR >= 100", fc=(0.9, 1, 0.9), fs=9.5)
box(30, 20, 10, 11, "bungee post\nat deck centre", fc=(1, 0.97, 0.9), fs=9.5)
box(47, 40, 14, 9, "XT60 + junction\nin the Pi box", fc=(0.9, 1, 0.9), fs=10)
box(66, 44, 18, 6, "F2 7.5 A -> arm bus board\n(screw terminal, not jack)", fs=9.5)
box(66, 36, 18, 6, "F3 5 A -> servo 7\n(own lead, V+ and GND)", fs=9.5)
box(47, 22, 14, 8, "F4 7.5 A -> ONE DDR-60G-5\n5 V, 8.1 A usable at 12 V in,\non the post above the box", fc=(1, 0.9, 0.9), ec=RED, fs=9.5)
box(89, 44, 19, 6, "arm servos ID 1 to 6", fc=(0.9, 1, 0.9)); box(89, 36, 19, 6, "carriage servo ID 7\n(belt drive)", fc=(0.9, 1, 0.9), fs=10)
box(66, 22, 18, 9, "Raspberry Pi (Pi 4 or 5,\nmodel NOT confirmed)\nruns the arm bus, the\ncarriage and the cameras", fs=10, bold=True)
box(89, 24, 19, 7, "powered USB hub\n(5 V from the DDR-60G-5, CHECK)", fs=10)
box(89, 8, 19, 12, "4 board cameras (USB)\n2 you own + 2 to buy,\nsame models;\nwrist camera (USB)", fs=10)
box(66, 8, 18, 9, "bus adapter (the arm's\nown board: USB to the\nservo bus)", fs=9.5)
arr((23, 45), (30, 45), RED, "12 V", ly=2.2); arr((40, 45), (47, 45), RED)
arr((61, 47), (66, 47), RED); arr((61, 42), (66, 39), RED)
ax.plot([54, 54], [40, 30.2], color=RED, lw=2.5); ax.add_patch(FancyArrowPatch((54, 40), (54, 30.2), arrowstyle="-|>", mutation_scale=18, color=RED, lw=2.5, zorder=4))
arr((84, 47), (89, 47), RED, lw=2); arr((84, 39), (89, 39), RED, lw=2)
arr((61, 26), (66, 26), RED, "5 V", ly=2.2)
arr((75, 22), (75, 17.2), BLU, "USB", lx=3.2, fs=10)
ax.plot([84, 87.3, 87.3], [12.5, 12.5, 44.7], color=BLU, lw=2.5, zorder=4)
arr((87.3, 36.8), (89, 36.8), BLU, lw=2.5); arr((87.3, 44.7), (89, 44.7), BLU, lw=2.5)
ax.plot([87.3, 87.3], [36.8, 44.7], color=BLU, lw=2.5, zorder=4)
ax.text(86.5, 19, "servo\nbus", fontsize=9, color=BLU, ha="right", va="center")
arr((84, 27.5), (89, 27.5), BLU, "USB", ly=2.2, fs=10)
arr((95, 24), (95, 20.2), BLU, "USB", lx=-3.2, fs=10)
ax.text(87, 46, "", fontsize=1)
ax.text(75, 5.5, "servo bus (3 wire, data + V+ + GND): arm servos 1 to 6 and servo 7 on one chain; servo 7 ALSO has its own power lead from F3,\nso its 1.7 A peak does not run through the board's jack or the chain's connectors. One supply: no V+ isolation needed.", fontsize=9, ha="center")
arr((66, 24.5), (23, 12), BLU, "Wi-Fi (radio): stills, commands, YOLO and voice on the laptop (#431)", lx=-5, ly=-4, ls="--", fs=10)
ax.text(1, 59.5, "D geometry rev 9, carriage rev 5d.  Wiring: ONE 29 A 12 V supply, the Pi on the platform. Red = power, blue = data, dashed = radio. Orange tags = open.", fontsize=14, fontweight="bold", va="bottom")
tag(13, 37.4, "stock: CHECK", 12); tag(35, 35.3, "wire: CHECK", 12); tag(54, 38.3, "XT60 x2: CHECK", 12)
key = fig.add_axes([0.01, 0.005, 0.98, 0.40]); key.axis("off")
L = ["CURRENT at 12 V (ESTIMATES, none measured): typical 4.7 A. WORST WORKING 8.2 A = 2 arm servos stalled 5.4 (STS3215 stall 2.7 A at 12 V, no-load 0.2 A, Waveshare ST3215 wiki) + servo 7 at its limit 1.7 + 5 V side 1.1. FULL STALL 19.0 A = 6 arm servos 16.2 + servo 7 1.7 + 1.1 (audit M7). LRS-150-12 hiccups at 13.8 to 17.5 A (datasheet: 110 to 140 percent): the rail would collapse and the Pi reset. LRS-350-12 hiccups at 31.9 A: a full stall is 66 percent of its 29 A and the rail holds; the servos' own latch (80 percent torque for 2.0 s, then 20 percent holding) ends the stall in about 2 s.",
"WIRE (audit M5): 14 AWG is 2.08 mm2, 8.29 mOhm/m. The 15 ft pair as bought is 4.57 m each way = 75.8 mOhm (85 hot). Drop at the Pi box: 0.41 V typical, 0.67 V at 8.2 A, 1.5 V at the 19 A stall (box at 10.3 V hot; the DDR-60G-5 needs 9.0 V: 1.3 V margin). 0.5 mm2 would drop 2.3 V at 8 A. Silicone, not drag-chain rated: inspect every 100 games. XT60 strain relief 50 mm behind each plug.",
"FUSES (audit M6): F1 20 A blade at the SUPPLY end: trunk wire and XT60 (30 A) against a hard short; it CANNOT trip on a stall (19 A). F2 7.5 A to the bus board's SCREW TERMINAL (not the barrel jack, whose rating is unknown); a full stall is 16.2 A on that branch and opens it within seconds. F3 5 A to servo 7's board: clears shorts; the 3-pin cable is protected by Torque_Limit 600 (1.7 A), not by the fuse. F4 7.5 A for the DDR-60G-5 (about 4 A in at its 8.1 A usable output and 10.3 V in; 53 percent of F4 in the Pi 5 worst case). Never hot-plug the loop with the supply on.",
"5 V (audit M8, rev 5d): ONE Mean Well DDR-60G-5 (9 to 36 V in, adjust 4.5 to 5.5 V, 216 g, 87.5 percent, $34.20 read) set to 5.2 V, DIN-clipped to a printed rail on a plate on the post above the Pi box. DERATED: with an input of 18 V or less the load is 75 percent = 8.1 A usable (datasheet curve and the unit label), not 10.8 A. Pi 4 worst 5.1 A = 62 percent (1.6 x load, passes a 30 percent margin); Pi 5 worst 7.1 A = 87 percent (1.15 x, FAILS the 30 percent margin: needs 9.2 A; the supply ratings are the worst case, a real load is lower). Fallback SD-50A-5 (10 A, 430 g, 15 W heat at 7.1 A) or RSD-60G-5 (12 A). Pi sees 5.12 V. A Pi 5 on a plain 5 V pigtail needs PSU_MAX_CURRENT=5000.",
"E-STOP: optional, not in the first build (the person at the power switch is the gate, as on Jack's rig). If you add one, put its contact in the arm (F2) and servo 7 (F3) branches only: a switch in the main feed also cuts the Pi (hard power-off of an SD card) and the Pi would not log why. Cutting the arm's power makes it sag under its own weight: decide before adding.",
"WHO DRIVES THE BUS (recommendation, agent's call): the Pi on the platform, as the team decided in #431 (PR #436 merged: Pi runs the game loop, the planner, servos and cameras; the laptop only serves YOLO, DINOv2 and voice). Why: the Replayer streams a target and reads the arm back every tick; over a cable loop that would need a drag-rated USB or RS-485 run of 4 m (USB 2.0 is out of spec past 5 m with no hub; typical drag-rated USB cable is 4.5 to 6 mm OD), a hung cable would stall the arm mid-move, and the loop would carry 5 conductors that flex 4.5e4 times. With the Pi on the platform only 2 wires cross. Bandwidth: 4 cameras MJPEG 1080p15 about 80 Mbit/s plus the wrist camera is below one USB 2.0 hub (480 Mbit/s, about 280 usable) behind the Pi 4's USB 3 port. Stills are taken with the arm parked, so Wi-Fi latency only delays a board read. If #431's Pi speed test says planning is too slow, its stated fallback (planner on the laptop, Pi as a servo server) uses the same wiring.",
"NOT KNOWN: the model of the Pi you own (#431's Pi 4 was an assumption), camera models, the hub model, pigtail listings (fuse and holder listings are read: Del City), the arm board's terminal rating, the rating of your spare 12 V adapter, the arm bus board's rated current, servo 7's minimum voltage register (a 0.5 V sag is expected at the peak), the real currents (measure in the far pose: #400)."]
y = 1.0
for l in L:
    w = textwrap.fill(l, 230); key.text(0, y, w, fontsize=10, va="top"); y -= 0.0405*(w.count("\n") + 1) + 0.016
fig.savefig(OUT + "d_wiring.png", dpi=100)
