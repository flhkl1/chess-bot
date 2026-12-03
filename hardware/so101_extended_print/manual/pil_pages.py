"""Schematic / text pages drawn with PIL: T.0 tips, 7.x cables, 9.2 checklist, STOP, bring-up.  python pil_pages.py <out dir>"""
import json, sys, pathlib, math
sys.path.insert(0, str(pathlib.Path(__file__).parent)); import compose as C
from PIL import Image, ImageDraw
O = pathlib.Path(sys.argv[1]); O.mkdir(parents=True, exist_ok=True); pages = []; F = C.font
def base(num, module, title, chip=C.ORANGE):
    pg = Image.new("RGB", (C.W, C.H), "white"); d = ImageDraw.Draw(pg)
    d.rounded_rectangle((30, 30, 330, 200), 28, fill=chip); d.text((180, 118), str(num), font=F(130 if len(str(num)) <= 3 else 100), fill="white", anchor="mm")
    d.text((365, 55), module, font=F(34, False), fill=(110, 110, 120)); d.text((365, 100), title, font=F(60), fill=C.DARK); return pg, d
def caption(d, t, y=1545, col=C.DARK): d.text((C.W//2, y), t, font=F(40), fill=col, anchor="mm")
def save(pg, pid, title, cap, parts=()):
    f = O/f"{pid}.png"; pg.save(f, optimize=True); pages.append(dict(id=pid, image=f.name, title=title, caption=cap, parts=list(parts)))
def card(d, x, y, w, h, fill=C.GREY, outline=(205, 205, 212)): d.rounded_rectangle((x, y, x+w, y+h), 24, fill=fill, outline=outline, width=4)
def wrap(d, text, font, maxw):
    words = text.split(); lines = []; cur = ""
    for w in words:
        t = (cur+" "+w).strip()
        if d.textlength(t, font=font) <= maxw: cur = t
        else: lines.append(cur); cur = w
    if cur: lines.append(cur)
    return lines
def para(d, text, x, y, font, maxw, fill=C.DARK, lh=None):
    lh = lh or font.size*1.25
    for ln in wrap(d, text, font, maxw): d.text((x, y), ln, font=font, fill=fill); y += lh
    return y
# ---------------- T.0 tips
pg, d = base("T.0", "Bag T · Partial teardown (only if you convert a built arm)", "Before you unbolt anything")
tips = [("1", "Take a photo of each joint first.", "Then you can see the old angle again."),
        ("2", "Draw a marker line across the horn and the link.", "The horn's screw pattern repeats every 90°, so a link can go back on turned. The new link goes on at the same angle as the old one."),
        ("3", "Do not turn the servo shafts while the links are off.", "A turned shaft moves the zero position of that joint."),
        ("4", "Tape a label with the joint number on each servo.", "Joints 1 to 6, base to gripper. Keep each joint's screws in its own bag."),
        ("5", "If a horn comes off a servo: marker line from the horn onto the servo body.", "Keep the M3×6 horn screw and refit the horn on the same spline position.")]
y = 235
for n, a, b in tips:
    h = 235 if n in "25" else 190; card(d, 40, y, C.W-80, h); d.ellipse((70, y+h/2-45, 160, y+h/2+45), fill=C.ORANGE); d.text((115, y+h/2), n, font=F(60), fill="white", anchor="mm")
    yy = para(d, a, 195, y+22, F(37), C.W-300); para(d, b, 195, yy+4, F(30, False), C.W-300, fill=(80, 80, 90)); y += h+18
d.text((C.W//2, 1500), "Arrows on the teardown pages: red = comes off. On the build pages: blue = goes on.", font=F(30), fill=(90, 90, 100), anchor="mm"); caption(d, "Order: the reverse of the build. Base and motor 1 stay as they are."); save(pg, "mT_0", "Before you unbolt anything", "Order: the reverse of the build. Base and motor 1 stay as they are.")
# ---------------- 7.1 same-direction cables
def plug(d, x, y, flip=False, w=170, h=100):
    d.rounded_rectangle((x, y, x+w, y+h), 14, fill=(240, 240, 232), outline=C.DARK, width=5)
    for i in range(3): d.ellipse((x+25+i*50, y+h/2-12, x+49+i*50, y+h/2+12), fill=C.DARK)
    for i, lab in enumerate(("1", "2", "3")): d.text((x+37+i*50, y+h+22), lab, font=F(30), fill=(100, 100, 110), anchor="mm")
WIRE = [(60, 60, 60), (215, 35, 35), (230, 190, 20)]; NAMES = ["GND", "VCC", "SIG"]
pg, d = base("7.1", "Bag 7 · Cables", "Same-direction cables only")
def cable(d, y, cross):
    x1, x2 = 200, 1230; plug(d, x1-170, y); plug(d, x2, y)
    for i in range(3):
        j = (2-i) if cross else i; ya = y+50+(i-1)*0+0; ax_ = x1+0; yb = y+50
        d.line((x1, y+37+i*0+ (i-1)*0, x1, y+37), fill=WIRE[i], width=1)
        p1 = (x1, y+30+i*20); p2 = (x2, y+30+j*20); d.line((p1, p2), fill=WIRE[i], width=10)
    for i, nm in enumerate(NAMES): d.text((x1-185, y+30+i*20), "", font=F(20))
card(d, 40, 240, C.W-80, 520, fill=(236, 248, 238), outline=(60, 160, 90)); d.text((80, 262), "OK: pin 1 to pin 1 at both ends", font=F(46), fill=(30, 120, 60))
cable(d, 400, False); d.text((C.W//2, 590), "GND (1)   VCC (2)   signal (3): same order at both plugs", font=F(34, False), fill=C.DARK, anchor="mm"); d.text((C.W-150, 285), "OK", font=F(70), fill=(30, 120, 60), anchor="mm")
card(d, 40, 800, C.W-80, 520, fill=(253, 238, 238), outline=C.RED); d.text((80, 822), "NOT OK: a reversed cable", font=F(46), fill=C.RED)
cable(d, 960, True); d.text((C.W//2, 1150), "GND ends up on the signal pin: this can damage the servo bus", font=F(34, False), fill=C.DARK, anchor="mm"); d.text((C.W-150, 845), "NO", font=F(70), fill=C.RED, anchor="mm")
d.text((C.W//2, 1400), "Wire colours above are only to show the order. Check your cables.", font=F(30, False), fill=(90, 90, 100), anchor="mm")
caption(d, "Check every cable is same-direction before it goes on a servo."); save(pg, "m7_1", "Same-direction cables only", "Check every cable is same-direction before it goes on a servo.")
# ---------------- 7.2 chain
pg, d = base("7.2", "Bag 7 · Cables", "Which cable goes where")
labels = ["board", "1", "2", "3", "4", "5", "6"]; names = ["controller", "pan", "lift", "elbow", "wrist flex", "wrist roll", "gripper"]
xs = [120+i*225 for i in range(7)]; yb = 520
for i, (x, lab) in enumerate(zip(xs, labels)):
    d.rounded_rectangle((x-70, yb-70, x+70, yb+70), 22, fill=(35, 35, 40) if i else (220, 225, 232), outline=C.DARK, width=5); d.text((x, yb), lab, font=F(60 if i else 36), fill="white" if i else C.DARK, anchor="mm")
    d.text((x, yb+105), names[i], font=F(26, False), fill=(90, 90, 100), anchor="mm")
for i in range(6):
    x1, x2 = xs[i]+70, xs[i+1]-70; long_ = i in (2, 3); col = C.ORANGE if long_ else (110, 110, 120)
    d.line((x1, yb, x2, yb), fill=col, width=18 if long_ else 10)
    if long_: d.text(((x1+x2)/2, yb-95), "LONG", font=F(32), fill=C.ORANGE, anchor="mm")
card(d, 40, 760, C.W-80, 640); y = 790
for t, col in (("Long cables (~570 mm): hop 2 to 3 and hop 3 to 4. Two needed, plus one spare. You have made one so far.", C.ORANGE), ("The other hops keep the stock cables.", (80, 80, 90)), ("Every cable same-direction, pin 1 to pin 1.", C.DARK), ("Rule behind the length: the stock hop cable plus at least 160 mm.", (80, 80, 90)), ("Plug the cables into the motors as you place them (see 2.3, 3.2, 4.3); the last cable runs from the board to motor 1.", (80, 80, 90)), ("A long cable you make yourself: crimp or solder, heat-shrink, continuity check: see 7.3.", (80, 80, 90)), ("The wrist camera USB cable must also reach along the longer arm: check it in 9.1.", (80, 80, 90))):
    y = para(d, t, 80, y, F(36 if col != (80, 80, 90) else 32, col != (80, 80, 90)), C.W-160, fill=col)+22
caption(d, "Two long cables on the two long hops; stock cables elsewhere."); save(pg, "m7_2", "Which cable goes where", "Two long cables on the two long hops; stock cables elsewhere.")
# ---------------- 7.3 slack loops + splice
pg, d = base("7.3", "Bag 7 · Cables", "Slack and splice")
card(d, 40, 240, C.W-80, 600)
d.text((80, 262), "Leave a small slack loop at every joint the cable crosses.", font=F(38), fill=C.DARK)
d.rounded_rectangle((200, 420, 640, 480), 20, fill=C.ORANGE, outline=C.DARK, width=4); d.rounded_rectangle((760, 420, 1400, 480), 20, fill=C.ORANGE, outline=C.DARK, width=4)
d.ellipse((650, 405, 750, 495), fill=(40, 40, 46), outline=C.DARK, width=4); d.text((700, 450), "joint", font=F(24), fill="white", anchor="mm")
pts = [(300, 500)] ; import numpy as np
for t in np.linspace(0, 1, 60): pts.append((300+t*1000, 505+60*math.sin(t*math.pi)+ (110*math.exp(-((t-0.5)/0.09)**2))))
d.line(pts, fill=(30, 30, 36), width=10, joint="curve"); d.text((700, 735), "10 to 15 mm of slack per joint: never pulled tight at either end of the range", font=F(30, False), fill=(80, 80, 90), anchor="mm")
card(d, 40, 880, C.W-80, 560)
d.text((80, 902), "If you made a long cable by splicing two shorter ones:", font=F(38), fill=C.DARK)
d.rounded_rectangle((200, 1010, 760, 1070), 20, fill=C.ORANGE, outline=C.DARK, width=4); d.rounded_rectangle((850, 1010, 1400, 1070), 20, fill=C.ORANGE, outline=C.DARK, width=4)
d.ellipse((760, 995, 850, 1085), fill=(40, 40, 46), outline=C.DARK, width=4)
d.line((250, 1040, 1350, 1040), fill=(30, 30, 36), width=10); d.rounded_rectangle((420, 1022, 580, 1058), 14, fill=(70, 120, 200), outline=C.DARK, width=3); d.text((500, 1100), "splice + sleeve: on the straight stretch of a link", font=F(28), fill=(70, 120, 200), anchor="mm")
y = 1150
for t in ("Solder colour to colour, pin 1 wire to pin 1 wire. Heat-shrink on each wire.", "Stagger the three joints by about 10 mm, one outer sleeve over all three.", "Check pin by pin for continuity, and for no short between pins, before you plug it in."):
    y = para(d, t, 80, y, F(31, False), C.W-160, fill=(60, 60, 70))+8
caption(d, "Splice on a straight stretch, never across a joint."); save(pg, "m7_3", "Slack and splice", "Splice on a straight stretch, never across a joint.")
# ---------------- 9.2 checklist
pg, d = base("9.2", "Bag 9 · Hand checks before power", "Last look, motors off")
items = [("Every joint moves end to end by hand with nothing pulling.", None), ("By hand, from about 54° back to about 66° forward of straight up (stop at the hard stop, never force): the spring never touches the plate, the cables or a servo.", None),
         ("Arm straight up: the spring is about 13 mm longer than the free length you wrote down in 6.2 (a pull of about 7.5 N with your measured spring).", None), ("Both pin stacks are snug and nothing sticks out where the arm can hit it.", None),
         ("Upper arm leaned back about 49° from straight up, elbow folded: at least 2 mm between the pin stack and the arm plates (page 6.7).", None), ("The follower has its own 12 V supply. No 5 V supply is connected to it.", None)]
y = 240
for t, _ in items:
    h = 175; card(d, 40, y, C.W-80, h); d.rounded_rectangle((70, y+h/2-34, 138, y+h/2+34), 12, fill="white", outline=C.DARK, width=6); para(d, t, 175, y+36, F(34), C.W-260); y += h+14
caption(d, "All ticked? Then go on to the STOP page."); save(pg, "m9_2", "Last look, motors off", "All ticked? Then go on to the STOP page.")
# ---------------- STOP
pg, d = base("STOP", "Read before the first power-on", "Hazards of the long follower", chip=C.RED)
R_ = 150; cx, cy = 1450, 115; pts = [(cx+R_*0.62*math.cos(math.radians(22.5+45*i)), cy+R_*0.62*math.sin(math.radians(22.5+45*i))) for i in range(8)]; d.polygon(pts, fill=C.RED); d.text((cx, cy), "STOP", font=F(46), fill="white", anchor="mm")
rows = [("12 V", "12 V only on the follower bus. Never mix voltages on one bus."), ("1=1", "Same-direction cables only: pin 1 to pin 1."), ("49°", "Never lean the powered upper arm back more than about 49° from straight up. The pin stack gets too close to the arm beyond that."),
        ("T11", "Clamp pull test T11 first (page 8.4). No fast motion before it passes."), ("PY", "Teleop only with src/robot/arms/leader_stock/teleop_long.py. Never lerobot-teleoperate or lerobot-record.")]
y = 250
for ic, t in rows:
    h = 215; card(d, 40, y, C.W-80, h, fill=(253, 240, 240), outline=C.RED); d.rounded_rectangle((70, y+30, 260, y+h-30), 20, fill=C.RED); d.text((165, y+h/2), ic, font=F(54 if len(ic) < 5 else 40), fill="white", anchor="mm")
    para(d, t, 290, y+34 if len(t) < 90 else y+22, F(36), C.W-340, fill=C.DARK); y += h+16
caption(d, "Prototype: the open checks are listed on the cover.", col=C.RED); save(pg, "m_STOP", "Hazards of the long follower", "Prototype: the open checks are listed on the cover.")
# ---------------- bring-up pointer
pg, d = base("Next", "After the build", "Next: bring-up")
card(d, 40, 260, C.W-80, 520)
y = para(d, "The build ends here. Bring-up (motor setup check, calibration, kinematic model, touch test) is a separate page.", 80, 290, F(42), C.W-160)+30
y = para(d, "Recalibrate after the conversion: the links are longer, so the old calibration is no longer valid.", 80, y, F(42), C.W-160, fill=C.RED)+30
card(d, 40, 820, C.W-80, 520)
para(d, "Where it is written: ASSEMBLY.md, sections 'Recalibrate' and 'Software changes', and README.md, 'Final assembly step: calibrate and teleoperate'.", 80, 850, F(36), C.W-160, fill=(80, 80, 90))
caption(d, "Next: bring-up."); save(pg, "m_next", "Next: bring-up", "Next: bring-up.")
json.dump(pages, open(O/"pil_pages.json", "w"), indent=1); print([p["id"] for p in pages])
