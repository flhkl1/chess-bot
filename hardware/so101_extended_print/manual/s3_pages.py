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
    ex = notes(["Photo first, then a marker line across the horn and the link.", "Keep the screws of this joint in a labelled bag."]) if horn else notes(["Keep the screws of this joint in a labelled bag."])
    C.page(f, "Bag T · Partial teardown", s["id"], s["title"], str(R/f"t_{s['id']}.png"), parts, s["caption"], cam=s["cam"], focus=s["focus"], margin=190, extra=ex)
    add(f"m{s['id']}", f, s["title"], s["caption"], [dict(name=p[1], qty=p[2]) for p in parts])
# ---------------- module 8
M8 = json.load(open(R/"s3b_meta.json")); L = M8["labels"]; cams = M8["m8_cam"]; P = lambda n: str(S2/f"th_{n}.png")
sh = (str(S2/"th_shoe.png"), "C-clamp shoe", 2); mat = (str(S2/"th_mat.png"), "cork-rubber mat", 1); foam = (str(S2/"th_foam.png"), "1 mm foam strip", 2); clamp = (str(S2/"th_clamp.png"), "C-clamp", 2)
def p8(pid, num, title, main, cam, parts, cap, labels, lines, size=31):
    f = O/f"{pid}.png"; C.page(f, "Bag 8 · Base hold-down (PROVISIONAL)", num, title, str(R/f"{main}.png"), parts, cap, cam=cam, labels=labels, extra=notes(lines, size=size)); add(pid, f, title, cap, [dict(name=p[1], qty=p[2]) for p in parts])
p8("m8_1", "8.1", "Shoes on the rear ears", "m8_1", cams[0], [sh], "One shoe on each rear side ear: the plate rests on the ear top.", [dict(p=L["ear_top"], t="rear side ear", dx=-60, dy=170, center=True, size=38, color=C.BLUE), dict(p=L["shoe_tip"], t="shoe", dx=0, dy=-120, center=True, size=38, color=C.BLUE)], ["Left AND right ear. Never both clamps on one side."])
p8("m8_2", "8.2", "Foam strip and mat", "m8_2", cams[0], [foam, mat], "A foam strip on each ear top, a cork-rubber mat under the base.", [], ["The mat goes under the base, shoes included. Nothing loose between base and table."])
p8("m8_3", "8.3", "Clamp on each shoe", "m8_3", cams[1], [clamp, sh], "One C-clamp on each shoe, lower jaw under the table.", [dict(p=L["pad"], t="clamp pad on the shoe", dx=0, dy=-190, center=True, size=36, color=C.BLUE)], ["Each clamp: at least 86 kgf on a bathroom scale.", "91 kgf with a 40 mm riser, 93 with 60 mm. 34 to 85: LIMITED. Under 34: FAIL.", "Gate T11 (docs/USER_CHECKLIST.md). Pan axis 75 to 100 mm from the playing area.", "Clamp drawn schematically."], size=27)
# ---------------- 9.1 panels
pg = Image.new("RGB", (C.W, C.H), "white"); d = ImageDraw.Draw(pg); d.rounded_rectangle((30, 30, 330, 200), 28, fill=C.ORANGE); d.text((180, 118), "9.1", font=F(130), fill="white", anchor="mm")
d.text((365, 55), "Bag 9 · Hand checks before power", font=F(34, False), fill=(110, 110, 120)); d.text((365, 100), "Each joint, end to end by hand", font=F(60), fill=C.DARK)
labs = [("r_lift_back", "upper arm 54° back from straight up"), ("r_lift_fwd", "upper arm 66° forward of straight up"), ("r_elbow_fold", "elbow folded flat (bend 178°)"), ("r_elbow_open", "elbow almost straight (bend 12°)"), ("r_wrist_up", "wrist: gripper 99° off the forearm line"), ("r_wrist_down", "wrist: gripper 91° off, other way")]
for i, (k, t) in enumerate(labs):
    r, c = divmod(i, 2); x = 40+c*780; y = 230+r*400
    d.rounded_rectangle((x, y, x+760, y+385), 22, fill=C.GREY, outline=(205, 205, 212), width=3)
    im, flat = C.load_rgba(str(R/f"p9_{k}.png"), C.GREY+(255,)); cb = C.crop_box(im, 10); t_ = flat.crop(cb); s = min(740/t_.width, 320/t_.height); t_ = t_.resize((int(t_.width*s), int(t_.height*s)), Image.LANCZOS); pg.paste(t_, (int(x+380-t_.width/2), int(y+10)))
    d.text((x+380, y+360), t, font=F(30), fill=C.DARK, anchor="mm")
d.rounded_rectangle((60, 1432, C.W-60, 1492), 16, fill=(255, 245, 235), outline=C.RED, width=4); d.text((C.W//2, 1462), "Also turn the wrist roll and open the gripper. Motors off: never force a stop.", font=F(31), fill=C.RED, anchor="mm")
d.text((C.W//2, 1545), "Nothing pulls, nothing rubs, no cable goes tight.", font=F(40), fill=C.DARK, anchor="mm"); f = O/"m9_1.png"; pg.save(f, optimize=True); add("m9_1", f, "Each joint, end to end by hand", "Nothing pulls, nothing rubs, no cable goes tight.")
# ---------------- cover
pg = Image.new("RGB", (C.W, C.H), "white"); d = ImageDraw.Draw(pg)
d.rectangle((0, 0, C.W, 190), fill=C.RED); d.text((C.W//2, 62), "PROTOTYPE: not final, not verified on hardware", font=F(56), fill="white", anchor="mm"); d.text((C.W//2, 134), "Open: steel-pin boss (T5)  ·  clamp pull test (T11)  ·  spring measured, sim re-check pending  ·  #138", font=F(31, False), fill="white", anchor="mm")
d.text((70, 235), "Long SO-101 follower", font=F(90), fill=C.DARK); d.text((70, 345), "Build manual", font=F(70), fill=C.ORANGE)
im, flat = C.load_rgba(str(R/"cover.png")); cb = C.crop_box(im, 20); t = flat.crop(cb); s = min(760/t.width, 1000/t.height); t = t.resize((int(t.width*s), int(t.height*s)), Image.LANCZOS); pg.paste(t, (C.W-t.width-60, 420))
bags = [("0", "Parts check"), ("T", "Teardown (only if you convert a built arm)"), ("1", "Base and motor 1"), ("2", "New shoulder bracket"), ("3", "Long upper arm"), ("4", "Long forearm"), ("5", "Wrist and gripper"), ("6", "Steel pins and spring"), ("7", "Cables"), ("8", "Base hold-down"), ("9", "Hand checks"), ("!", "STOP: read before power-on")]
y = 440
for n, tx in bags:
    d.ellipse((70, y, 130, y+60), fill=C.RED if n == "!" else C.ORANGE); d.text((100, y+30), n, font=F(34), fill="white", anchor="mm"); d.text((150, y+30), tx, font=F(30 if len(tx) < 30 else 25), fill=C.DARK, anchor="lm"); y += 82
d.text((C.W//2, 1500), "Pictures first. Follow the bags in order. Bring-up (calibration) comes after.", font=F(34, False), fill=(90, 90, 100), anchor="mm"); f = O/"m_cover.png"; pg.save(f, optimize=True); add("m_cover", f, "Long SO-101 follower: build manual", "Prototype: open checks T5, T4, T11 (#138).")
json.dump(pages, open(O/"s3_pages.json", "w"), indent=1); print([p["id"] for p in pages])
