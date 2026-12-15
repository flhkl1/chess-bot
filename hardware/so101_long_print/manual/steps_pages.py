"""Pages for modules 2-4 (steps_meta.json + renders) and the parts pages (module 0) + the 1:1 fastener identifier.
 python steps_pages.py <renders dir> <out dir>"""
import json, sys, pathlib, math
sys.path.insert(0, str(pathlib.Path(__file__).parent)); import compose as C
from PIL import Image, ImageDraw
R = pathlib.Path(sys.argv[1]); O = pathlib.Path(sys.argv[2]); O.mkdir(parents=True, exist_ok=True); pages = []
meta = json.load(open(R/"steps_meta.json")); TH = lambda k: str(R/f"th_{k}.png")
def inset31(pg, d, to_page):
    x0, y0 = 40, 240; W_ = 330
    for i, nm in enumerate("AB"):
        im = Image.open(R/f"inset_3_1{nm}.png").convert("RGBA"); bg = Image.new("RGBA", im.size, "white"); bg.alpha_composite(im); sub = bg.convert("RGB").resize((W_, W_), Image.LANCZOS)
        xx = x0+i*(W_+30); d.rounded_rectangle((xx-5, y0-5, xx+W_+5, y0+W_+75), 16, fill="white", outline=C.BLUE, width=5); pg.paste(sub, (xx, y0))
        d.text((xx+W_/2, y0+W_+38), ["this side: 4 screws", "other side: 4 screws"][i], font=C.font(26), fill=C.BLUE, anchor="mm")
def note_lines(lines, y=1160, col=C.RED, size=31):
    def ex(pg, d, to_page):
        f = C.font(size)
        for i, t in enumerate(lines[::-1]):
            yy = y-i*(size+36); w = d.textlength(t, font=f); d.rounded_rectangle((60, yy-8, 60+w+40, yy+size+22), 16, fill=(255, 245, 235), outline=col, width=4); d.text((80, yy), t, font=f, fill=col)
    return ex
MARK = "Line the link up with your marker line from T.0. Fresh build: the LeRobot docs give no horn angle."
EXTRA = {"1.1": note_lines(["Converting a built arm? Skip Bag 1: the base and motor 1 stay.", "Fit both horns first (drive and passive side); the top horn gets one M3×6 horn screw."], col=C.BLUE),
         "1.2": note_lines(["Converting a built arm? Skip Bag 1: the base and motor 1 stay."], col=C.BLUE),
         "2.1": note_lines(["Magenta arrow = spring pin side. The arm's spring ear (3.1) goes on this SAME side.", MARK], col=C.RED, size=28),
         "2.3": note_lines(["Plug a cable into motor 2 first: its sockets sit against the holder."]), "3.2": note_lines(["Plug the LONG cable (hop 2 to 3) into motor 3 first."]), "4.3": note_lines(["Plug the LONG cable (hop 3 to 4) into motor 4 first."]),
         "4.1": note_lines([MARK], size=28), "5.1": note_lines(["Camera stays on the gripper (not drawn). Check its USB cable reaches along the arm (9.1).", MARK], col=C.BLUE, size=27)}
n31 = note_lines(["Magenta arrow = spring ear. It must face the SAME side as the bracket's pin (2.1).", MARK], size=28)
def both31(pg, d, tp): inset31(pg, d, tp); n31(pg, d, tp)
for s in meta:
    f = O/f"m{s['id'].replace('.', '_')}.png"
    C.page(f, s["module"], s["id"], s["title"], str(R/f"step_{s['id']}.png"), [(TH(k), lab, q) for k, lab, q in s["parts"]], s["caption"], cam=s["cam"], focus=s["focus"], margin=170, extra=(both31 if s["id"] == "3.1" else EXTRA.get(s["id"])), labels=([dict(p=s["marks"][0], t="spring pin side" if s["id"] == "2.1" else "spring ear", dx=0, dy=-110, center=True, size=36, color=(200, 25, 175))] if s.get("marks") else ()))
    pages.append(dict(id=f"m{s['id']}", image=f.name, title=s["title"], caption=s["caption"], parts=[dict(name=l, qty=q) for _, l, q in s["parts"]]))
# ---------------- grid pages
def grid(pid, num, title, items, caption, cols=3, sub="Bag 0 · Parts check", tint=None, note=None):
    pg = Image.new("RGB", (C.W, C.H), "white"); d = ImageDraw.Draw(pg)
    d.rounded_rectangle((30, 30, 330, 200), 28, fill=C.ORANGE); d.text((180, 118), str(num), font=C.font(130), fill="white", anchor="mm")
    d.text((365, 55), sub, font=C.font(34, False), fill=(110, 110, 120)); d.text((365, 100), title, font=C.font(60), fill=C.DARK)
    rows = math.ceil(len(items)/cols); top = 235; bot = 1470 if not note else 1400; ch = (bot-top)/rows; cw = (C.W-60)/cols
    for i, (png, label, qty) in enumerate(items):
        r, c = divmod(i, cols); x = 30+c*cw; y = top+r*ch
        d.rounded_rectangle((x+8, y+8, x+cw-8, y+ch-8), 24, fill=C.GREY, outline=(205, 205, 212), width=3)
        im, flat = C.load_rgba(png, C.GREY+(255,)); cb = C.crop_box(im, 8); t = flat.crop(cb); s = min((cw-60)/t.width, (ch-130)/t.height, 3.0); t = t.resize((max(1, int(t.width*s)), max(1, int(t.height*s))), Image.LANCZOS)
        pg.paste(t, (int(x+cw/2-t.width/2), int(y+20+(ch-130-t.height)/2)))
        fl = C.font(30 if cols <= 3 else 25)
        if d.textlength(label, font=fl) > cw-40:
            ws = label.split(); k = len(ws)//2; ln = [" ".join(ws[:k]), " ".join(ws[k:])]
            for j, tx in enumerate(ln): d.text((x+cw/2, y+ch-80+j*34), tx, font=C.font(23), fill=C.DARK, anchor="mm")
        else: d.text((x+cw/2, y+ch-62), label, font=fl, fill=C.DARK, anchor="mm")
        if qty: d.text((x+cw-34, y+34), f"×{qty}", font=C.font(52), fill=C.ORANGE, anchor="rm")
    if note: d.rounded_rectangle((60, 1415, C.W-60, 1485), 16, fill=(255, 245, 235), outline=C.RED, width=4); d.text((C.W//2, 1450), note, font=C.font(31), fill=C.RED, anchor="mm")
    d.text((C.W//2, 1545), caption, font=C.font(40), fill=C.DARK, anchor="mm")
    f = O/f"{pid}.png"; pg.save(f, optimize=True); pages.append(dict(id=pid, image=f.name, title=title, caption=caption, parts=[dict(name=l, qty=q) for _, l, q in items]))
T6 = R.parent/"m6e"; M = lambda k: str(R/f"th_{k}.png"); T = lambda k: str(T6/f"{k}.png")
grid("m0_1", "0.1", "New printed parts (orange)", [(M("bracket"), "shoulder bracket + spring strut", 1), (M("upper_arm"), "long upper arm, 28 cm, + spring ear", 1), (M("under_arm"), "long forearm, 28 cm", 1), (M("shoe"), "C-clamp shoe", 2)], "These four prints are new. Everything else is reused.", cols=2)
grid("m0_2", "0.2", "Reused parts and servos (grey, black)", [(M("base"), "base", 1), (M("base_motor_holder"), "base motor holder", 1), (M("motor_holder_base"), "shoulder motor holder", 1), (M("motor_holder_wrist"), "wrist motor holder", 1), (M("wrist_roll_pitch"), "wrist roll / pitch (in the wrist unit)", 1), (M("wrist_roll_follower"), "gripper (in the wrist unit, camera stays on it)", 1), (M("waveshare_plate"), "board mounting plate (stays on the base)", 1), (M("motor"), "12 V servos: 6 in all (5 and 6 sit inside the gripper unit)", 6)], "Reused from your old arm: wrist unit T.1, holders T.2 and T.6; 2, 3, 4 move.", cols=3)
grid("m0_3", "0.3", "Hardware", [(T("t_spring"), "spring 1.2 × 12 × 70 (box has 4)", 1), (T("t_m5x40"), "M5 × 40 button bolt", 1), (T("t_m5x25"), "M5 × 25 button bolt", 1), (T("t_washer"), "washer DIN 9021, M5", 4), (T("t_nut"), "thin nut M5", 2), (M("locker"), "medium thread locker", 1), (M("m2"), "M2 × 6 (servo bags)", None), (M("m3"), "M3 × 6 (servo bags)", None), (M("cable"), "long cable ~570 mm: 2 needed + 1 spare (you've made 1)", 2), (M("mat"), "cork-rubber mat", 1), (M("foam"), "1 mm foam strip, one per ear top", 2), (M("clamp"), "C-clamp", 2)], "Hardware for the whole build.", cols=4)
grid("m0_4", "0.4", "Tools", [(M("screwdriver"), "small screwdriver", None), (M("hexkey"), "3 mm hex key", None), (M("spanner"), "8 mm spanner / pliers", None), (M("cutters"), "side cutters", None), (M("cable"), "cable kit: iron, solder, heat-shrink, multimeter", None), (M("hacksaw"), "hacksaw / bolt cutter", None), (M("file"), "file (bolt ends)", None), (T("t_bit"), "5.5 mm drill bit", None), (T("t_bit"), "7 mm drill bit", None), (M("marker"), "marker", None), (M("tape"), "masking tape", None), (T("t_ruler"), "ruler", None), (T("t_bag"), "1 kg bag (sugar)", None), (M("scale"), "bathroom scale", None)], "Tools used somewhere in the build.", cols=4)
grid("m0_5", "0.5", "Printed, but not part of the arm", [(M("old_upper"), "OLD 19 cm link: NOT used", 1), (M("old_under"), "OLD 18 cm link: NOT used", 1), (M("camera_mount"), "spare camera mount (not used)", 1), (M("gauge0"), "fit gauge 'zero' (test print)", 1), (M("gauge1"), "fit gauge 'tight' (test print)", 1)], "Put these aside. The real links are the 28 cm ones.", cols=3, note="not part of the arm: do not mix the old short links up with the 28 cm ones")
# ---------------- 1:1 identifier (Letter, 300 dpi)
K = 300/25.4
def ident():
    W_, H_ = 2550, 3300; pg = Image.new("RGB", (W_, H_), "white"); d = ImageDraw.Draw(pg); F = C.font
    d.text((120, 90), "Which screw is which? Actual size", font=F(90), fill=C.DARK); d.text((120, 200), "Print at 100% (actual size, no 'fit to page'). Check the bar: it must measure 50 mm.", font=F(48, False), fill=C.RED)
    x0, y0 = 120, 330; d.line((x0, y0, x0+50*K, y0), fill="black", width=6)
    for i in range(0, 51, 5): d.line((x0+i*K, y0-(30 if i % 10 == 0 else 18), x0+i*K, y0+8), fill="black", width=5)
    d.text((x0+50*K+30, y0), "50 mm", font=F(44), fill="black", anchor="lm")
    STEEL = (150, 160, 175); OUT = (30, 30, 36)
    def screw(x, y, d_, L, hd, hk, label, sub, dome=False):
        # head at top (y), shank pointing down; length measured UNDER the head
        hw = hd*K/2; hh = hk*K; sw = d_*K/2; Ls = L*K
        if dome: d.pieslice((x-hw, y-hh*1.0, x+hw, y+hh*1.0+hh), 180, 360, fill=STEEL, outline=OUT, width=4); d.rectangle((x-hw, y, x+hw, y+2), fill=STEEL)
        else: d.rounded_rectangle((x-hw, y-hh, x+hw, y), 12, fill=STEEL, outline=OUT, width=4)
        d.rectangle((x-sw, y, x+sw, y+Ls), fill=STEEL, outline=OUT, width=4)
        for k in range(1, int(L)): d.line((x-sw, y+k*K, x+sw, y+k*K+K*0.25), fill=(110, 120, 135), width=2)
        d.line((x+hw+40, y, x+hw+40, y+Ls), fill=C.BLUE, width=4); d.line((x+hw+25, y, x+hw+55, y), fill=C.BLUE, width=4); d.line((x+hw+25, y+Ls, x+hw+55, y+Ls), fill=C.BLUE, width=4)
        d.text((x+hw+75, y+Ls/2), f"{L} mm", font=F(40), fill=C.BLUE, anchor="lm"); d.text((x, y+Ls+70), label, font=F(70), fill=C.DARK, anchor="mm"); d.text((x, y+Ls+135), sub, font=F(34, False), fill=(90, 90, 100), anchor="mm")
    base = 520
    screw(420, base+60, 2.0, 6, 4.0, 1.6, "M2 × 6", "thread 2 mm; head shape may differ")
    screw(900, base+60, 3.0, 6, 5.6, 2.4, "M3 × 6", "thread 3 mm; head shape may differ")
    screw(1500, base+60, 5.0, 25, 9.5, 2.75, "M5 × 25", "button head, length under the head", dome=True)
    screw(2050, base+60, 5.0, 40, 9.5, 2.75, "M5 × 40", "button head, length under the head", dome=True)
    y1 = 1650
    cx, cy = 480, y1+250; ro, ri = 7.5*K, 2.65*K
    d.ellipse((cx-ro, cy-ro, cx+ro, cy+ro), fill=(205, 210, 218), outline=OUT, width=4); d.ellipse((cx-ri, cy-ri, cx+ri, cy+ri), fill="white", outline=OUT, width=4)
    d.rectangle((cx-ro, cy+ro+60, cx+ro, cy+ro+60+1.2*K), fill=(205, 210, 218), outline=OUT, width=3); d.text((cx+ro+30, cy+ro+60+0.6*K), "1.2 mm thick", font=F(34), fill=C.BLUE, anchor="lm")
    d.text((cx, cy+ro+190), "washer DIN 9021, M5", font=F(60), fill=C.DARK, anchor="mm"); d.text((cx, cy+ro+250), "outer 15 mm, hole 5.3 mm (NOT the small DIN 125)", font=F(34, False), fill=(90, 90, 100), anchor="mm")
    cx = 1500; R_ = 4.0/math.cos(math.pi/6)*K; hexp = [(cx+R_*math.cos(math.radians(60*i+30)), cy+R_*math.sin(math.radians(60*i+30))) for i in range(6)]
    d.polygon(hexp, fill=(170, 178, 190), outline=OUT, width=4); d.ellipse((cx-2.5*K, cy-2.5*K, cx+2.5*K, cy+2.5*K), fill="white", outline=OUT, width=4)
    d.rectangle((cx-4*K, cy+ro+60, cx+4*K, cy+ro+60+2.7*K), fill=(170, 178, 190), outline=OUT, width=3); d.text((cx+4*K+30, cy+ro+60+1.35*K), "2.7 mm thick", font=F(34), fill=C.BLUE, anchor="lm")
    d.text((cx, cy+ro+190), "thin nut DIN 439, M5", font=F(60), fill=C.DARK, anchor="mm"); d.text((cx, cy+ro+250), "8 mm across flats, only 2.7 mm thick", font=F(34, False), fill=(90, 90, 100), anchor="mm")
    d.text((120, 3150), "Screw length is measured under the head. M2 and M3 screws come in the servo bags; compare the length and the thread diameter.", font=F(36, False), fill=(90, 90, 100))
    pg.save(O/"m0_6_actual_size.png", dpi=(300, 300), optimize=True); pg.save(O/"m0_6_actual_size.pdf", resolution=300.0)
    pages.append(dict(id="m0_6", image="m0_6_actual_size.png", title="Which screw is which? Actual size", caption="Print at 100%: the 50 mm bar must measure 50 mm.", parts=[], print_size="Letter 8.5x11 in, 300 dpi", pdf="m0_6_actual_size.pdf"))
ident(); json.dump(pages, open(O/"m_steps_pages.json", "w"), indent=1); print([p["id"] for p in pages])
