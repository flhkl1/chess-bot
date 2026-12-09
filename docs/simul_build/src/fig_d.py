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
box(3, 40, 20, 10, "ONE 12 V supply\n12.5 A / 150 W or more\n(LRS-150-12 $29 read; CHECK stock)\n+ 15 A blade fuse F1\nat the supply end", bold=True, fs=10);
box(3, 24, 20, 8, "optional e-stop (not in the\nfirst build): F2 + F3 branches only", fc=(0.97, 0.97, 0.97), fs=9.5, ls="--")
box(3, 8, 20, 8, "laptop / router\n(Wi-Fi 5 GHz only)", fs=10)
box(30, 38, 10, 12, "14 AWG\n(2.5 mm2) pair\nfine-strand,\n4 m, R >= 100", fc=(0.9, 1, 0.9), fs=9.5)
box(30, 20, 10, 11, "bungee post\nat deck centre", fc=(1, 0.97, 0.9), fs=9.5)
box(47, 40, 14, 9, "XT60 + junction\nin the Pi box", fc=(0.9, 1, 0.9), fs=10)
box(66, 44, 18, 6, "F2 7.5 A -> arm bus board\n(barrel jack, arm only)", fs=9.5)
box(66, 36, 18, 6, "F3 5 A -> servo 7\n(own lead, V+ and GND)", fs=9.5)
box(47, 22, 14, 8, "F4 3 A -> 12 to 5 V buck\n5 A (CHECK)", fc=(1, 0.9, 0.9), ec=RED, fs=9.5)
box(89, 44, 19, 6, "arm servos ID 1 to 6", fc=(0.9, 1, 0.9)); box(89, 36, 19, 6, "carriage servo ID 7\n(belt drive)", fc=(0.9, 1, 0.9), fs=10)
box(66, 22, 18, 9, "Raspberry Pi (Pi 4, #431)\nruns the arm bus, the\ncarriage and the cameras", fs=10, bold=True)
box(89, 24, 19, 7, "powered USB hub\n(CHECK)", fs=10)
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
ax.text(1, 59.5, "D rev 5.  Wiring: ONE 12 V supply, the Pi on the platform. Red = power, blue = data, dashed = radio. Orange tags = open.", fontsize=14, fontweight="bold", va="bottom")
tag(13, 37.4, "supply: CHECK", 12); tag(35, 35.3, "wire: CHECK", 12); tag(54, 38.3, "XT60 x2: CHECK", 12)
key = fig.add_axes([0.01, 0.005, 0.98, 0.40]); key.axis("off")
L = ["CURRENT BUDGET at 12 V (A 6.5 and C, ESTIMATES, none measured): typical = arm 3.4 + servo 7 moving 0.23 + Pi, hub, 5 cameras 12 W through the buck 1.1 = 4.7 A (56 W). WORST = arm 5.5 (TWO servos stalled together, shoulder + elbow: STS3215 stall 2.7 A each at 12 V, Waveshare ST3215 wiki; no-load 0.2 A) + servo 7 at its torque limit 1.7 + 1.1 = 8.3 A (100 W). Three arm servos stalled together would be 11 A. A 12 V 12.5 A supply runs at 66 percent of its rating in the worst case, 38 percent typical (a 10 A one would be at 83 percent). The arm's own 12 V 5 A supply cannot carry it (A 6.5), so it stays spare.",
"WIRE: round trip over 4 m (loop slack included). 0.5 mm2 (C, D step 10): 2.28 V drop at 8.3 A, 1.29 V typical: too much. 1.5 mm2: 0.76 V / 0.43 V. 2.5 mm2 (14 AWG): 0.46 V / 0.26 V (3.8 percent at the worst case). Recommended 14 AWG fine-stranded silicone pair, loop radius 100 mm or more (about 20 x its 5 mm OD). Not drag-chain rated: inspect every 100 games, keep a spare. The 24 V feed of C would also work but needs two bucks (24 to 12 V 10 A and 24 to 5 V) on the platform: more parts for no gain at 4 m.",
"FUSES: F1 15 A blade, in a holder at the SUPPLY end (14 AWG carries far more, so the cable and plug are protected). F2 7.5 A arm, F3 5 A servo 7 (stall 2.7 A), F4 3 A buck, in the Pi box. The arm's own 5.5 mm barrel jack stays on the arm branch only (stock arm load, as shipped). Connectors: XT60 at the supply end of the loop and at the Pi box (30 A rated, polarised). Never hot-plug the loop with the supply on.",
"E-STOP: optional, not in the first build (the person at the power switch is the gate, as on Jack's rig). If you add one, put its contact in the arm (F2) and servo 7 (F3) branches only: a switch in the main feed also cuts the Pi (hard power-off of an SD card) and the Pi would not log why. Cutting the arm's power makes it sag under its own weight: decide before adding.",
"WHO DRIVES THE BUS (recommendation, agent's call): the Pi on the platform, as the team decided in #431 (PR #436 merged: Pi runs the game loop, the planner, servos and cameras; the laptop only serves YOLO, DINOv2 and voice). Why: the Replayer streams a target and reads the arm back every tick; over a cable loop that would need a drag-rated USB or RS-485 run of 4 m (USB 2.0 is out of spec past 5 m with no hub; typical drag-rated USB cable is 4.5 to 6 mm OD), a hung cable would stall the arm mid-move, and the loop would carry 5 conductors that flex 4.5e4 times. With the Pi on the platform only 2 wires cross. Bandwidth: 4 cameras MJPEG 1080p15 about 80 Mbit/s plus the wrist camera is below one USB 2.0 hub (480 Mbit/s, about 280 usable) behind the Pi 4's USB 3 port. Stills are taken with the arm parked, so Wi-Fi latency only delays a board read. If #431's Pi speed test says planning is too slow, its stated fallback (planner on the laptop, Pi as a servo server) uses the same wiring.",
"NOT KNOWN: Pi model you own (Pi 4 4 GB per #431: check), camera models, hub and buck models, supply and wire listings, the arm bus board's rated current, servo 7's minimum voltage register (a 0.5 V sag is expected at the peak), the real currents (measure in the far pose: #400)."]
y = 1.0
for l in L:
    w = textwrap.fill(l, 230); key.text(0, y, w, fontsize=10, va="top"); y -= 0.0405*(w.count("\n") + 1) + 0.016
fig.savefig(OUT + "d_wiring.png", dpi=100)
