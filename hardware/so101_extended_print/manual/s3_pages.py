"""Slice 3 pages: cover, teardown T.1-T.7, module 8 (hold-down), module 9.1 panels.  python s3_pages.py <renders dir (s3)> <out dir>"""
import json, sys, pathlib, math
sys.path.insert(0, str(pathlib.Path(__file__).parent)); import compose as C
from PIL import Image, ImageDraw
R = pathlib.Path(sys.argv[1]); O = pathlib.Path(sys.argv[2]); O.mkdir(parents=True, exist_ok=True); S2 = R.parent/"s2"; pages = []; F = C.font
def add(pid, f, title, cap, parts=()): pages.append(dict(id=pid, image=pathlib.Path(f).name, title=title, caption=cap, parts=list(parts)))
def notes(lines, y=1160, col=C.RED, size=31):
    def ex(pg, d, to_page):
        f = C.font(size)
        for i, t in enumerate(lines[::-1]):
            yy = y-i*(size+36); w = d.textlength(t, font=f); d.rounded_rectangle((60, yy-8, 60+w+40, yy+size+22), 16, fill=(255, 245, 235), outline=col, width=4); d.text((80, yy), t, font=f, fill=col)
    return ex
# ---------------- teardown
TM = json.load(open(R/"t_meta.json")); sd = (str(S2/"th_screwdriver.png"), "small screwdriver", 1); mk = (str(S2/"th_marker.png"), "marker", 1)
for s in TM:
    f = O/f"m{s['id'].replace('.', '_')}.png"; horn = s["id"] in ("T.1", "T.3", "T.5", "T.7")
    parts = [sd, mk] if horn else [sd]
    extra_l = {"T.1": ["Unplug the cable to motor 5 and the camera's USB first."], "T.2": ["Unplug this motor's cables first."], "T.4": ["Unplug this motor's cables first."], "T.6": ["Unplug this motor's cables first."], "T.7": ["Converting: after T.7 skip Bag 1 and go straight to 2.1."]}.get(s["id"], [])
    base_l = ["Photo first, then a marker line across the horn and the link.", "Keep the screws of this joint in a labelled bag."] if horn else ["Keep the screws of this joint in a labelled bag."]
    ex = notes(extra_l+base_l, size=29)
    C.page(f, "Bag T · Partial teardown", s["id"], s["title"], str(R/f"t_{s['id']}.png"), parts, s["caption"], cam=s["cam"], focus=s["focus"], margin=190, extra=ex)
    add(f"m{s['id']}", f, s["title"], s["caption"], [dict(name=p[1], qty=p[2]) for p in parts])
# ---------------- module 8
M8 = json.load(open(R/"s3b_meta.json")); L = M8["labels"]; cams = M8["m8_cam"]; P = lambda n: str(S2/f"th_{n}.png")
sh = (str(S2/"th_shoe.png"), "C-clamp shoe", 2); mat = (str(S2/"th_mat.png"), "cork-rubber mat", 1); foam = (str(S2/"th_foam.png"), "1 mm foam strip", 2); clamp = (str(S2/"th_clamp.png"), "C-clamp", 2)
def p8(pid, num, title, main, cam, parts, cap, labels, lines, size=31):
    f = O/f"{pid}.png"; C.page(f, "Bag 8 · Base hold-down (PROVISIONAL)", num, title, str(R/f"{main}.png"), parts, cap, cam=cam, labels=labels, extra=notes(lines, size=size)); add(pid, f, title, cap, [dict(name=p[1], qty=p[2]) for p in parts])
p8("m8_1", "8.1", "Shoes on the rear ears", "m8_1", cams[0], [sh], "One shoe on each rear side ear, the plate resting on the ear top.", [dict(p=L["ear_top"], t="rear side ear", dx=-60, dy=170, center=True, size=38, color=C.BLUE), dict(p=L["shoe_tip"], t="shoe (leg outside the ear)", dx=0, dy=-120, center=True, size=36, color=C.BLUE), dict(p=L["rear_tip"], t="REAR: table edge side", dx=0, dy=-100, center=True, size=36, color=C.RED, tcolor=C.RED)], ["Left AND right ear. Never both clamps on one side.", "Plate on the ear top, leg down outside the ear, flat on the table."], size=29)
p8("m8_2", "8.2", "Foam strip and mat", "m8_2", cams[0], [foam, mat, sh], "Per ear: ear top, foam strip, then the shoe. Cork mat under the base.", [dict(p=L["foam"], t="foam strip, 1 per ear", dx=-150, dy=170, center=True, size=36, color=C.BLUE), dict(p=L["rear_tip"], t="REAR", dx=0, dy=-100, center=True, size=36, color=C.RED, tcolor=C.RED)], ["The mat goes under the base and the shoe legs. Nothing loose between base and table."], size=29)
p8("m8_3", "8.3", "Clamp on each shoe", "m8_3", cams[1], [clamp, sh], "One C-clamp on each shoe, lower jaw under the table.", [dict(p=L["pad"], t="clamp pad on the shoe", dx=0, dy=-190, center=True, size=36, color=C.BLUE)], ["Each clamp: at least 86 kgf. How to measure it: next page (8.4).", "Clamp drawn schematically. Not safe to run until the pull test T11 passes (8.4).", "Pan axis (centre of the base motor's shaft): 80 to 100 mm from the near edge of the squares,", "not the frame (100 recommended)."], size=28)
# ---- 8.4 clamp force + T11
pg = Image.new("RGB", (C.W, C.H), "white"); d = ImageDraw.Draw(pg); d.rounded_rectangle((30, 30, 330, 200), 28, fill=C.ORANGE); d.text((180, 118), "8.4", font=F(130), fill="white", anchor="mm")
d.text((365, 55), "Bag 8 · Base hold-down (PROVISIONAL)", font=F(34, False), fill=(110, 110, 120)); d.text((365, 100), "Clamp force and the pull test", font=F(60), fill=C.DARK)
d.rectangle((60, 520, 700, 590), fill=(220, 190, 140), outline=C.DARK, width=4); d.rounded_rectangle((300, 430, 640, 520), 10, fill=(236, 236, 240), outline=C.DARK, width=4); d.rounded_rectangle((420, 450, 520, 490), 6, fill=(40, 60, 40)); d.text((470, 470), ">= 86", font=F(30), fill="white", anchor="mm")
d.polygon([(380, 430), (380, 395), (560, 395), (560, 430)], fill=C.ORANGE, outline=C.DARK); d.text((470, 412), "shoe", font=F(24), fill=C.DARK, anchor="mm")
d.rounded_rectangle((650, 365, 690, 650), 6, fill=(110, 150, 220), outline=C.DARK, width=3); d.rounded_rectangle((300, 365, 690, 395), 6, fill=(110, 150, 220), outline=C.DARK, width=3); d.rounded_rectangle((60, 590, 690, 620), 6, fill=(110, 150, 220), outline=C.DARK, width=3)
d.text((210, 555), "table", font=F(28), fill=C.DARK, anchor="mm"); d.text((780, 450), "bathroom scale on the table,", font=F(32), fill=C.DARK); d.text((780, 490), "shoe on the scale, clamp over", font=F(32), fill=C.DARK); d.text((780, 530), "scale and table edge: read it.", font=F(32), fill=C.DARK)
for i, (col, t) in enumerate(((C.RED, "under 34 kgf: FAIL, use the toe clamps"), ((235, 160, 20), "34 to 85: LIMITED, only with the TCP <= 250 mm rule"), ((40, 160, 80), "86 or more: PASS (91 / 93 with the 40 / 60 mm riser)"))):
    d.rounded_rectangle((60, 700+i*80, 100, 750+i*80), 8, fill=col); d.text((125, 725+i*80), t, font=F(34), fill=C.DARK, anchor="lm")
y = 960
for t in ("2. Torch on shoes and ear: no whitening, no crack, no crushing.", "3. Lift: luggage scale on the base's rear edge, pull UP 20 kgf, 10 min: lift under 0.3 mm.", "4. Slide: pull the base sideways with 5 kgf: it moves under 0.5 mm.", "5. Rock the base by hand: no rocking, no click.", "All five before any fast motion. Source: docs/USER_CHECKLIST.md, T11."):
    d.text((70, y), t, font=F(32, False), fill=C.DARK); y += 62
d.text((C.W//2, 1545), "Squeeze each clamp onto the scale first, then do the pull test.", font=F(40), fill=C.DARK, anchor="mm"); f = O/"m8_4.png"; pg.save(f, optimize=True); add("m8_4", f, "Clamp force and the pull test", "Squeeze each clamp onto the scale first, then do the pull test.")
# ---------------- 9.1 panels
pg = Image.new("RGB", (C.W, C.H), "white"); d = ImageDraw.Draw(pg); d.rounded_rectangle((30, 30, 330, 200), 28, fill=C.ORANGE); d.text((180, 118), "9.1", font=F(130), fill="white", anchor="mm")
d.text((365, 55), "Bag 9 · Hand checks before power", font=F(34, False), fill=(110, 110, 120)); d.text((365, 100), "Each joint, end to end by hand", font=F(60), fill=C.DARK)
labs = [("r_lift_back", "upper arm 54° back from straight up"), ("r_lift_fwd", "upper arm 66° forward of straight up"), ("r_elbow_fold", "elbow folded flat (bend 178°)"), ("r_elbow_open", "elbow almost straight (bend 12°)"), ("r_wrist_up", "wrist: gripper 99° off the forearm line"), ("r_wrist_down", "wrist: gripper 91° off, other way")]
for i, (k, t) in enumerate(labs):
    r, c = divmod(i, 2); x = 40+c*780; y = 230+r*400
    d.rounded_rectangle((x, y, x+760, y+385), 22, fill=C.GREY, outline=(205, 205, 212), width=3)
    im, flat = C.load_rgba(str(R/f"p9_{k}.png"), C.GREY+(255,)); cb = C.crop_box(im, 10); t_ = flat.crop(cb); s = min(740/t_.width, 320/t_.height); t_ = t_.resize((int(t_.width*s), int(t_.height*s)), Image.LANCZOS); pg.paste(t_, (int(x+380-t_.width/2), int(y+10)))
    d.text((x+380, y+360), t, font=F(30), fill=C.DARK, anchor="mm")
for i_, t_ in enumerate(("Move each joint only to its hard stop, motors off; never force it. Also turn the wrist roll, open the gripper.", "The wrist camera's USB cable must reach along the arm without pulling at any joint (full range).")):
    d.rounded_rectangle((40, 1395+i_*70, C.W-40, 1455+i_*70), 16, fill=(255, 245, 235), outline=C.RED, width=4); d.text((C.W//2, 1425+i_*70), t_, font=F(27), fill=C.RED, anchor="mm")
d.text((C.W//2, 1545), "Nothing pulls, nothing rubs, no cable goes tight.", font=F(40), fill=C.DARK, anchor="mm"); f = O/"m9_1.png"; pg.save(f, optimize=True); add("m9_1", f, "Each joint, end to end by hand", "Nothing pulls, nothing rubs, no cable goes tight.")
# ---------------- cover
pg = Image.new("RGB", (C.W, C.H), "white"); d = ImageDraw.Draw(pg)
d.rectangle((0, 0, C.W, 230), fill=C.RED); d.text((C.W//2, 50), "PROTOTYPE: not final, not verified on hardware", font=F(54), fill="white", anchor="mm")
for i_, t_ in enumerate(("T5: 24 h creep check of the printed pin bosses (open)", "T11: clamp pull test (open)   ·   T4: spring rate, measured 2026-12-02; sim re-check pending", "All tracked in #138")): d.text((C.W//2, 108+i_*38), t_, font=F(29, False), fill="white", anchor="mm")
d.text((70, 275), "Long SO-101 follower", font=F(90), fill=C.DARK); d.text((70, 380), "Build manual", font=F(70), fill=C.ORANGE)
d.text((70, 1440), "Converting a built arm: do bag T, skip bag 1.   Arrows: blue = goes on, red = comes off.", font=F(30), fill=C.DARK)
im, flat = C.load_rgba(str(R/"cover.png")); cb = C.crop_box(im, 20); t = flat.crop(cb); s = min(760/t.width, 1000/t.height); t = t.resize((int(t.width*s), int(t.height*s)), Image.LANCZOS); pg.paste(t, (C.W-t.width-60, 420))
bags = [("0", "Parts check"), ("T", "Teardown (only if you convert a built arm)"), ("1", "Base and motor 1"), ("2", "New shoulder bracket"), ("3", "Long upper arm"), ("4", "Long forearm"), ("5", "Wrist and gripper"), ("6", "Steel pins and spring"), ("7", "Cables"), ("8", "Base hold-down"), ("9", "Hand checks"), ("!", "STOP: read before power-on")]
y = 480
for n, tx in bags:
    d.ellipse((70, y, 130, y+60), fill=C.RED if n == "!" else C.ORANGE); d.text((100, y+30), n, font=F(34), fill="white", anchor="mm"); d.text((150, y+30), tx, font=F(30 if len(tx) < 30 else 25), fill=C.DARK, anchor="lm"); y += 78
d.text((C.W//2, 1535), "Pictures first. Follow the bags in order. Bring-up (calibration) comes after.", font=F(34, False), fill=(90, 90, 100), anchor="mm"); f = O/"m_cover.png"; pg.save(f, optimize=True); add("m_cover", f, "Long SO-101 follower: build manual", "Prototype: open checks T5, T4, T11 (#138).")
json.dump(pages, open(O/"s3_pages.json", "w"), indent=1); print([p["id"] for p in pages])
