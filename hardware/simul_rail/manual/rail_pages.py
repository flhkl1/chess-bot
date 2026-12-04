"""PNG pages of the rail build manual (text pages drawn with PIL, render pages through compose.page).  python rail_pages.py <out dir> [--steps]"""
import json, sys, pathlib, math
import compose as C
import rail_content as T
from PIL import Image, ImageDraw
OUT = pathlib.Path(sys.argv[1]); OUT.mkdir(parents=True, exist_ok=True); F = C.font; pages = []
WORK = pathlib.Path.home()/".cache/claude-scratch/railman/work"


def base(num, module, title, chip=C.ORANGE):
    pg = Image.new("RGB", (C.W, C.H), "white"); d = ImageDraw.Draw(pg)
    d.rounded_rectangle((30, 30, 330, 200), 28, fill=chip); d.text((180, 118), str(num), font=F(130 if len(str(num)) <= 3 else 96), fill="white", anchor="mm")
    d.text((365, 55), module, font=F(34, False), fill=(110, 110, 120)); d.text((365, 100), title, font=F(60), fill=C.DARK); return pg, d


def wrap(d, text, font, maxw):
    words = text.split(); lines = []; cur = ""
    for w in words:
        t = (cur+" "+w).strip()
        if d.textlength(t, font=font) <= maxw: cur = t
        else: lines.append(cur); cur = w
    if cur: lines.append(cur)
    return lines


def para(d, text, x, y, font, maxw, fill=C.DARK, lh=None):
    lh = lh or font.size*1.28
    for ln in wrap(d, text, font, maxw): d.text((x, y), ln, font=font, fill=fill); y += lh
    return y


def card(d, x, y, w, h, fill=C.GREY, outline=(205, 205, 212)): d.rounded_rectangle((x, y, x+w, y+h), 24, fill=fill, outline=outline, width=4)


def draft_bar(d, y=1500):
    d.rounded_rectangle((30, y, C.W-30, y+60), 14, fill=(255, 245, 235), outline=C.RED, width=4); d.text((C.W//2, y+30), "DRAFT: not final. Station positions (#345), wheel test (#229), arm base hold-down (#61) open.", font=F(28), fill=C.RED, anchor="mm")


def save(pg, pid, title, cap, parts=()):
    f = OUT/f"{pid}.png"; pg.save(f, optimize=True); pages.append(dict(id=pid, image=f.name, title=title, caption=cap, parts=list(parts)))


def table(d, x, y, cols, rows, widths, fs=26, rh=None, head=C.ORANGE):
    """cells are wrapped with the SAME font they are drawn with (first column bold); every wrapped line is asserted to fit its cell"""
    rh = rh or fs*1.9; xs = [x]
    for w in widths: xs.append(xs[-1]+w)
    hf = F(fs-4); d.rounded_rectangle((x, y, xs[-1], y+rh), 8, fill=head)
    for i, c in enumerate(cols):
        assert d.textlength(c, font=hf) <= widths[i]-14, f"table header too wide: {c}"
        d.text((xs[i]+8, y+rh/2), c, font=hf, fill="white", anchor="lm")
    y += rh
    for r in rows:
        fonts = [F(fs-3, i == 0) for i in range(len(r))]
        cells = [wrap(d, str(c), fonts[i], widths[i]-20) for i, c in enumerate(r)]
        for i, c in enumerate(cells):
            for ln in c: assert d.textlength(ln, font=fonts[i]) <= widths[i]-12, f"table cell overflow: {ln}"
        h = max(len(c) for c in cells)*(fs+1)+14
        d.rectangle((x, y, xs[-1], y+h), outline=(205, 205, 212), fill="white")
        for i, c in enumerate(cells):
            for j, ln in enumerate(c): d.text((xs[i]+10, y+8+j*(fs+1)), ln, font=fonts[i], fill=C.DARK)
        y += h
    return y


# ------------------------------------------------------------------ cover
def cover():
    pg = Image.new("RGB", (C.W, C.H), "white"); d = ImageDraw.Draw(pg)
    d.rectangle((0, 0, C.W, 190), fill=C.RED); d.text((C.W//2, 62), "DRAFT: not final, not verified on hardware", font=F(56), fill="white", anchor="mm")
    d.text((C.W//2, 134), "Open: station positions (#345, #315), wheel bench test (#229), arm base hold-down (#61)", font=F(30, False), fill="white", anchor="mm")
    d.text((70, 235), "Simul rail", font=F(100), fill=C.DARK); d.text((70, 350), "Build manual, on top of a 2x4 deck", font=F(56), fill=C.ORANGE)
    ov = WORK/"steps"/"step_6.2.png"
    if ov.exists():
        im, flat = C.load_rgba(str(ov)); cb = C.crop_box(im, 20); t = flat.crop(cb); s = min(1500/t.width, 700/t.height); t = t.resize((int(t.width*s), int(t.height*s)), Image.LANCZOS); pg.paste(t, ((C.W-t.width)//2, 440)); d.text((C.W//2, 1160), "deck of 2x4s, 4080 beam, two MGN15 rails, carriage, chain tray", font=F(28, False), fill=(110, 110, 120), anchor="mm")
    bags = [("0", "Parts, tools, inserts"), ("1", "The 2x4 deck"), ("2", "Beam"), ("3", "Rails"), ("4", "Carriage"), ("5", "Belt drive"), ("6", "Limits and cables"), ("7", "First power-on and test"), ("!", "STOP: hazards")]
    y = 1180
    for i, (n, tx) in enumerate(bags):
        x = 70+(i % 3)*500; yy = y+(i//3)*70
        d.ellipse((x, yy, x+54, yy+54), fill=C.RED if n == "!" else C.ORANGE); d.text((x+27, yy+27), n, font=F(30), fill="white", anchor="mm"); d.text((x+70, yy+27), tx, font=F(28), fill=C.DARK, anchor="lm")
    d.text((C.W//2, 1500), "Everything goes ON TOP of the deck: no slot through it, no work under it.", font=F(34, False), fill=(90, 90, 100), anchor="mm"); save(pg, "cover", "Simul rail build manual (draft)", "Draft.")


# ------------------------------------------------------------------ 0.1 what depends on what
def depends():
    pg, d = base("0.1", "Bag 0 · Read first", "What is fixed, what is not")
    card(d, 40, 240, C.W-80, 560, fill=(236, 248, 238), outline=(60, 160, 90)); d.text((70, 262), "Does NOT depend on the station positions:", font=F(40), fill=(30, 120, 60)); y = 330
    for t in T.DEPENDS["independent"]: y = para(d, "• "+t, 80, y, F(31, False), C.W-160)+4
    card(d, 40, 830, C.W-80, 650, fill=(253, 240, 240), outline=C.RED); d.text((70, 852), "DOES depend (open, #345, #315, #61):", font=F(40), fill=C.RED); y = 920
    for t in T.DEPENDS["depends"]: y = para(d, "• "+t, 80, y, F(30, False), C.W-160)+8
    draft_bar(d); save(pg, "0_1", "What is fixed, what is not", "Build the beam, rails, carriage and drive now; place boards later.")


# ------------------------------------------------------------------ BOM / tools / inserts pages
def bom(pid, num, title, rows, cols, widths, per_page=9, tag="buy"):
    chunks = [rows[i:i+per_page] for i in range(0, len(rows), per_page)]
    for n, ch in enumerate(chunks):
        pg, d = base(f"{num}{'abcdef'[n] if len(chunks) > 1 else ''}", "Bag 0 · Parts check", title)
        y = table(d, 30, 230, cols, ch, widths, fs=26); draft_bar(d); save(pg, f"{pid}{'abcdef'[n] if len(chunks) > 1 else ''}", title, "Estimates, no purchases made.")


def tools():
    pg, d = base("0.5", "Bag 0 · Parts check", "Tools")
    y = table(d, 30, 230, ["Tool", "Used for"], [list(t) for t in T.TOOLS], [800, 740], fs=27)
    draft_bar(d); save(pg, "0_5", "Tools", "Tools used somewhere in the build.")


def inserts():
    pg, d = base("0.6", "Bag 0 · Parts check", "Inserts: kit and sizes")
    y = para(d, T.INSERT_ASSUMPTION, 40, 225, F(26, False), C.W-80, fill=C.RED)+8
    rows = [[a, str(b), c, e, f, g] for a, b, c, e, f, g in [(i[0], i[1], i[2], i[3], i[4], i[5]) for i in T.INSERTS]]
    y = table(d, 30, y, ["Insert", "Kit", "O.D. mm", "Pilot mm", "Key mm", "Used for (O.D. and pilot are typical values)"], rows, [150, 80, 130, 140, 120, 930], fs=25)+10
    for t in T.INSERT_NOTES: y = para(d, "• "+t, 40, y, F(23, False), C.W-80)+3
    draft_bar(d); save(pg, "0_6", "Inserts: kit and sizes", "Test every pilot size on a scrap of the same 2x4.")


def lumber():
    pg, d = base("1.1", "Bag 1 · The 2x4 deck", "Pick straight boards")
    # three board defect sketches: cup, bow, twist
    def board_sketch(x, y, kind, label):
        card(d, x, y, 490, 360)
        if kind == "cup":
            d.line([(x+40, y+210), (x+245, y+230), (x+450, y+210)], fill=C.DARK, width=8); d.line([(x+40, y+250), (x+245, y+270), (x+450, y+250)], fill=C.DARK, width=8); d.line([(x+40, y+210), (x+40, y+250)], fill=C.DARK, width=8); d.line([(x+450, y+210), (x+450, y+250)], fill=C.DARK, width=8)
            d.text((x+245, y+300), "across: 1 to 3 mm", font=F(28), fill=C.RED, anchor="mm")
        elif kind == "bow":
            pts = [(x+30+i*21, y+210-60*math.sin(math.pi*i/20)) for i in range(21)]; d.line(pts, fill=C.DARK, width=10); d.text((x+245, y+300), "over 3 m: up to 5 mm", font=F(28), fill=C.RED, anchor="mm")
        else:
            d.polygon([(x+30, y+150), (x+430, y+170), (x+460, y+230), (x+60, y+210)], outline=C.DARK, fill=(240, 220, 190), width=6); d.text((x+245, y+300), "twist: board rocks", font=F(28), fill=C.RED, anchor="mm")
        d.text((x+245, y+40), label, font=F(34), fill=C.DARK, anchor="mm")
    board_sketch(40, 240, "cup", "cup"); board_sketch(555, 240, "bow", "bow"); board_sketch(1070, 240, "twist", "twist")
    y = 640
    for t in ("Buy 18 boards 2x4x10 ft (actual 38 x 89 x 3048 mm). Lay each on the floor and sight along it, then rock it on a flat floor.", "Reject twisted boards (they rock) and any board that bows more than 5 mm over its length. Expect 1 to 3 mm of cup across 89 mm: that is normal (docs/SIMUL_RAIL.md 3f).", "The 14 straightest boards are the planks, the other 4 become the 8 cross rails. Let them sit indoors for a few days first (wood moves).", "Alternate the growth rings when you lay the planks (page 1.2) so cups cancel.", "The aluminium beam carries the straightness (page 2.3); the deck only has to be flat to about 0.5 mm under the brackets."):
        y = para(d, "• "+t, 60, y, F(32, False), C.W-120)+10
    draft_bar(d); save(pg, "1_1", "Pick straight boards", "Straight boards first: flatness is cheaper at the lumber yard than with a plane.")


def lumber_cut():
    pg, d = base("1.1b", "Bag 1 · The 2x4 deck", "Cut list and screws")
    y = table(d, 30, 230, ["Part", "Name", "Qty", "Length", "From"], [list(r) for r in T.LUMBER_CUT], [100, 300, 100, 330, 710], fs=27)+30
    for t in ("Deck width = 14 x 89 = 1246 mm (49 in); length 3048 mm (10 ft). The beam layout needs 2.62 m of beam and 2.46 m of rail: an 8 ft deck (2438 mm) is too short; 12 ft is not needed.",
              "Cross rails 1246 mm on edge (89 mm tall), first at x = 59 mm, last at x = 2989 mm, pitch about 419 mm; planks lie flat across them.", "Screws: #8 x 2-1/2 in (64 mm), 2 per crossing, pre-drill 3 mm, countersink; 14 planks x 8 rails x 2 = 224, buy 250.",
              "Mass about 85 kg (pine at 480 kg/m3, estimate): rest it on supports under every cross-rail end and the middle ones, or screw on legs.", T.LOADS_NOTE):
        y = para(d, "• "+t, 40, y, F(28, False), C.W-80)+8
    draft_bar(d); save(pg, "1_1b", "Cut list and screws", "18 boards: 14 planks + 4 for the 8 cross rails.")


def wiring_b():
    pg, d = base("6.4", "Bag 6 · Option B: NEMA17 + SKR", "Wiring (proposal)")
    boxes = {"mains": (60, 300, 330, 140), "24V PSU": (480, 300, 330, 140), "SKR Mini E3 V3": (900, 300, 470, 300), "NEMA17": (900, 740, 330, 140), "X-min": (1300, 740, 250, 80), "X-max": (1300, 840, 250, 80), "PC / Pi (USB)": (480, 700, 330, 140), "arm 12 V PSU": (60, 700, 330, 140)}
    for k, (x, y, w, h) in boxes.items(): d.rounded_rectangle((x, y, x+w, y+h), 16, fill=C.GREY, outline=C.DARK, width=4); d.text((x+w/2, y+h/2), k, font=F(30), fill=C.DARK, anchor="mm")
    for a, b, col in (("mains", "24V PSU", C.RED), ("24V PSU", "SKR Mini E3 V3", C.RED), ("PC / Pi (USB)", "SKR Mini E3 V3", C.BLUE)):
        (x1, y1, w1, h1), (x2, y2, w2, h2) = boxes[a], boxes[b]; d.line((x1+w1, y1+h1/2, x2, y2+h2/2 if a != "PC / Pi (USB)" else y2+250), fill=col, width=8)
    d.line((1135, 600, 1135, 740), fill=C.DARK, width=8); d.line((1370, 540, 1425, 540, 1425, 740), fill=C.DARK, width=6); d.line((1370, 570, 1450, 570, 1450, 840), fill=C.DARK, width=6)
    y = 960
    for t in ("24 V supply on a fused, covered mains inlet (5 A fuse on the 24 V branch); common ground at the SKR board.", "NEMA17 4-wire cable in the chain; the two KW12-3 switches wired normally-closed to X-min and X-max (a cut wire reads as pressed).", "The arm keeps its own 12 V supply and USB; they ride in the same chain. Keep the stepper wires away from the camera cable.", "No driver for Marlin exists in the repo: a thin USB-serial wrapper (G28 X, G1 X.., M114) must be written (the sim carriage model exists)."):
        y = para(d, "• "+t, 40, y, F(29, False), C.W-80)+8
    draft_bar(d); save(pg, "6_4", "Wiring (proposal)", "SKR board, 24 V supply, two switches: proposed, not wired.")


def stop_page():
    pg, d = base("STOP", "Read before the first power-on", "Hazards", chip=C.RED)
    rows = [("MAINS", "The 24 V supply is mains: fused inlet, covered terminals, never touch it powered."), ("PINCH", "The carriage and belt can pinch: keep fingers out, power off to adjust."), ("ARM", "Never run the real arm on the carriage until the plate holds the base (#61, T11) and the stops have been tested slowly with no arm."), ("LIMITS", "Test both end switches by hand BEFORE any move: a switch that does not read pressed means no motion."), ("E-STOP", "The arm's e-stop stays; the supply switch cuts the drive. Soft limits 20 mm inside the switches."), ("TOP", "Everything is on top of the deck: no slot, no under-deck work.")]
    y = 250
    for ic, t in rows:
        h = 190; card(d, 40, y, C.W-80, h, fill=(253, 240, 240), outline=C.RED); d.rounded_rectangle((70, y+30, 280, y+h-30), 20, fill=C.RED); d.text((175, y+h/2), ic, font=F(44), fill="white", anchor="mm"); para(d, t, 310, y+30, F(34), C.W-380); y += h+14
    draft_bar(d); save(pg, "stop", "Hazards", "Prototype: everything here is untested.")


def lane_diagram():
    pg, d = base("6.2a", "Bag 6 · Cables on top (both options)", "Why the lane needs 100 mm")
    sc = 6.0; x0 = C.W/2-200; zb = 900          # y mm -> px; table top line at zb
    def X(y): return x0+y*sc
    def Z(z): return zb-z*sc
    d.rectangle((40, zb, C.W-40, zb+30), fill=(220, 190, 140))                                  # deck
    d.rectangle((X(-40), Z(40), X(40), Z(0)), fill=(200, 205, 215), outline=C.DARK, width=3); d.text((X(0), Z(20)), "beam 4080", font=F(26), fill=C.DARK, anchor="mm")
    for yy in (-20, 20): d.rectangle((X(yy-7.5), Z(50), X(yy+7.5), Z(40)), fill=(150, 160, 175), outline=C.DARK, width=2)
    d.rectangle((X(-55), Z(62), X(55), Z(56)), fill=(190, 195, 205), outline=C.DARK, width=3); d.text((X(0), Z(66)), "carriage plate 110 mm", font=F(24), fill=C.DARK, anchor="mm")
    d.rectangle((X(-30), Z(95), X(30), Z(62)), fill=(60, 60, 66)); d.text((X(0), Z(80)), "arm base", font=F(24), fill="white", anchor="mm")
    d.rectangle((X(44), Z(15), X(74), Z(2.5)), fill=C.ORANGE, outline=C.DARK, width=3); d.text((X(59), Z(8)), "chain", font=F(22), fill="white", anchor="mm")
    d.rectangle((X(44), Z(71), X(74), Z(56)), fill=C.ORANGE, outline=C.DARK, width=3)
    d.arc((X(44)-60, Z(71), X(44)+60, Z(15)), 90, 270, fill=C.ORANGE, width=14)
    for edge, lab, col, an, dz in ((75, "75 mm: lane fits (pan axis 100 mm)", (30, 120, 60), "lm", 118), (55, "55 mm: no lane (pan axis 80 mm)", C.RED, "rm", 132)):
        d.line((X(edge), Z(0), X(edge), Z(dz-6)), fill=col, width=5); d.text((X(edge)+(12 if an == "lm" else -12), Z(dz)), lab, font=F(26), fill=col, anchor=an)
    d.line((X(0), Z(-12), X(75), Z(-12)), fill=C.BLUE, width=4); d.text((X(37), Z(-27)), "75 mm from the beam line", font=F(24), fill=C.BLUE, anchor="mm")
    y = 1040
    for t in ("The chain lies FLAT (30 wide x 15 high, bend R28, bend plane vertical): lane width about 30 mm, height 71 mm at the carriage end.", "Lane = beam edge (40 mm) + 35 mm: the near edge of the boards must be at least 75 mm from the beam line. The pan axis 100 mm from the playing area, with a 25 mm border, gives exactly that; 80 mm does not.", "The chain top (71 mm) is 9 mm under the arm's shoulder bracket sweep (about 80 mm): NOT checked against the arm in the sim; check by hand and with a sim run.", "Option A (loose loop) has the same lane problem: a hanging loop beside the beam needs the same strip, and must not drag across the boards."):
        y = para(d, "• "+t, 40, y, F(29, False), C.W-80)+10
    draft_bar(d); save(pg, "6_2a", "Why the lane needs 100 mm", "Cables beside the beam need a 35 mm strip.")


def plate_drawing():
    import numpy as np
    pg, d = base("4.1", "Bag 4 · Option B: carriage", "Make the carriage plate")
    sc = 4.6; ox, oy = 150+300/2*sc-300/2*sc+100, 560           # plate centre in px
    cx0, cy0 = 160+150*sc, 520
    def P(x, y): return (cx0+x*sc, cy0-y*sc)
    d.rectangle((P(-150, 55)[0], P(-150, 55)[1], P(150, -55)[0], P(150, -55)[1]), fill=(225, 228, 236), outline=C.DARK, width=5)
    for bx_ in (-80, 80):
        for by in (-20, 20):
            x1, y1 = P(bx_-29.4, by+16); x2, y2 = P(bx_+29.4, by-16); d.rectangle((x1, y1, x2, y2), outline=(120, 130, 150), width=2)
            for a in (-12.5, 12.5):
                for b in (-12.5, 12.5):
                    px, py = P(bx_+a, by+b); d.ellipse((px-5, py-5, px+5, py+5), fill="white", outline=C.RED, width=3)
    lugs = [(119.2-48-0, -35.0), (119.2-48, 35.0), (17.2-48, -40.0), (17.2-48, 40.0)]      # repo lug_positions(90, 48) are measured from the plate centre line x origin, pan axis = plate centre + 48
    for lx, ly in [(119.2-0-48+48-48, -35.0)]: pass
    pan = (48.0, 0.0)
    for lx, ly in [(119.2-150+150-119.2+119.2, -35.0)]: pass
    lugs_plate = [(l[0], l[1]) for l in [(119.2, -35.0), (119.2, 35.0), (17.2, -40.0), (17.2, 40.0)]]
    for lx, ly in lugs_plate:
        px, py = P(lx, ly); d.ellipse((px-8, py-8, px+8, py+8), fill="white", outline=C.BLUE, width=4)
    px, py = P(*pan); d.line((px-14, py, px+14, py), fill=C.DARK, width=3); d.line((px, py-14, px, py+14), fill=C.DARK, width=3); d.text((px+16, py-22), "pan axis (x = 48)", font=F(22), fill=C.DARK)
    d.text((P(0, 70)[0], P(0, 70)[1]), "300 x 110 x 6 mm, 6061", font=F(28), fill=C.DARK, anchor="mm")
    d.text((100, 810), "red: 16 x M3 clearance 3.4 mm (4 block patterns 25 x 25 mm at x = +-80, y = +-20)", font=F(25), fill=C.RED, anchor="lm")
    d.text((100, 845), "blue: 4 x M5 5.5 mm for the arm base (provisional #61: drill LAST)", font=F(25), fill=C.BLUE, anchor="lm")
    y = 900
    for t in ("Route 1 (recommended): 6061 aluminium 6 mm (1/4 in) from a 12 x 12 in plate: saw to 300 x 110, deburr, drill with a hand drill and the paper template at 100% (print the plate view from hardware/simul_rail/stl/carriage_plate_along.stl or this page); no CNC.", "Route 2: 18 mm plywood (EI about 2.3 x the 6 mm aluminium plate, docs/SIMUL_RAIL.md 4.2): block screws need M3x22 and the same holes; wood creeps: re-tighten after a week.", "Route 3 (NOT recommended): printed plate. 300 mm does not fit the X1C (256 mm): it would need 3 pieces with fish plates; PLA E is 3.5 GPa vs 69 GPa: a 6 mm printed plate is about 20 x less stiff, a 12 mm one about 3 x. NO FE was run: do not use it for the arm without one.", "The motor and idler holes are drilled THROUGH the printed parts as templates (motor_mount, idler_bracket): not on this drawing; the repo's plate STL also has two belt slots at the -x end that the side-belt layout does not use: leave them out."):
        y = para(d, "• "+t, 40, y, F(25, False), C.W-80)+8
    draft_bar(d); save(pg, "4_1", "Make the carriage plate", "Cut, deburr, drill 16 + 4 holes; the rest through the printed parts.")


def text_page(pid, num, module, title, bullets, cap, fs=29, box=None):
    pg, d = base(num, module, title); y = 240
    for t in bullets:
        if isinstance(t, tuple): d.text((40, y), t[0], font=F(36), fill=C.ORANGE); y += 52; continue
        y = para(d, "• "+t, 40, y, F(fs, False), C.W-80)+12
    draft_bar(d); save(pg, pid, title, cap)


def power_pages():
    text_page("5_5", "5.5", "Bag 5 · Option B: drive", "Tension and count the steps", [
        "Tension: slide the motor mount on its two M4 slots until the belt is snug; the free span should ring when plucked and must not lift the carriage or bow the plate. Then tighten.",
        "Count the steps per mm: GT2 pitch 2 mm, 20 teeth, 200 steps x 16 microsteps: 80 steps/mm (docs/SIMUL_RAIL.md 5). Jog 1000.0 mm and measure with a tape; correct M92 X by the ratio.",
        "The model assumes a belt stiffness of 24 to 50 N/mm (EA 25 kN: ASSUMED, no datasheet): measure it in the stretch test (page 7.3).",
        "Cut the belt to length LAST, leaving 100 mm of tail at each clamp."], "Snug, not tight: then measure.")
    text_page("7_1", "7.1", "Bag 7 · First power-on", "Power on with no arm", [
        ("Before the supply is on",),
        "Mains cover on, fuse in. Multimeter: no short between 24 V and GND at the SKR terminals; no continuity between the motor phases and the frame.",
        "Check both switches with the meter: normally-closed, so the switch reads closed (continuity) until pressed.",
        ("Power on",),
        "Plug USB, flash Marlin (see 7.2), open a serial terminal at 115200, send M119: both endstops must read 'open' (not triggered) when free, 'TRIGGERED' when pressed by hand.",
        "Jog slowly: G91 then G1 X10 F300 (5 mm/s). The carriage must move 10 mm toward +x (or flip the motor plug / the direction setting). Move it by hand to each end: the switch must trip before the bump stop.",
        "Never run the arm on the plate yet."], "10 mm at 5 mm/s, switches checked first.")
    text_page("7_2", "7.2", "Bag 7 · First power-on", "Marlin settings (proposal)", [
        "Start from the SKR Mini E3 V3.0 example configuration that ships with Marlin 2.1.x; only the X axis is used. Flash by copying firmware.bin to the SD card.",
        "From docs/SIMUL_RAIL.md 5: M92 X80 (80 steps/mm), mechanical endstops on X-min and X-max wired normally-closed, software end stops 20 mm inside the switches, G28 X homes to X-min (back off 5 mm and re-home slowly), G1 X<mm> F<mm/min> moves, M114 reports the position, all over USB serial at 115200.",
        "Motor current: TMC2209 UART, start at 800 mA (NEMA17 rated 2 A) and raise only if it skips steps. Start with 100 mm/s and 500 mm/s2; docs/SIMUL_RAIL.md 5 expects 0.5 m/s and 1 m/s2 to be possible (not tested).",
        "StallGuard is NOT used for homing (a belt carriage is not a reliable stall target): mechanical switches only.",
        "Driver disable on USB loss: M0 / stepper timeout. The driver stays energised while the arm works (steppers hold weakly unpowered).",
        "No code in the repo talks to this board: the carriage driver (src/robot/carriage_driver.py) is for the STS3215 variant; a thin USB-serial wrapper must be written. Not done."], "Standard settings, written down, not yet tried.")
    text_page("7_3", "7.3", "Bag 7 · First power-on", "Slide-and-return and twist tests", [
        ("Test 1: slide and return",),
        "Dial indicator on a stand at the deck, tip on the plate edge. Home. Zero the indicator. Move 1000 mm out and back (G1 X1000 then G28 X) 20 times; write the indicator reading after each return.",
        "Target: all returns within 0.1 mm; accept 0.2 mm (the planner margins are millimetres and the stops are calibrated per square, docs/SIMUL_RAIL.md 7). Larger: check belt tension, the clamp, a switch that bounces.",
        ("Test 2: belt stretch",),
        "Push the plate 5 mm by hand against the belt (motor energised) with a spring scale: stiffness = force / 5 mm. Expect 24 to 50 N/mm (assumed). Post the number on #229.",
        ("Test 3: twist (the #229 test, for rails)",),
        "Stick 0.5 m across the rails, 2 kg on its end = 9.8 N.m (the same test as docs/SIMUL_RAIL.md 3h). Laser or dial on the plate. Pass: under 0.5 mm of tip shift at 0.5 m, no lift-off; the model expects 0.16 mm.",
        "Record: date, belt tension, the 20 return readings, stiffness and twist numbers: post on #229 and #345."], "Return within 0.1 mm, twist under 0.5 mm.", fs=28)


def notes_fn(lines, y=1170, size=26, col=C.BLUE):
    f = F(size, True); out = []
    d0 = ImageDraw.Draw(Image.new("RGB", (10, 10)))
    for t in lines: out += wrap(d0, t, f, C.W-160)
    def ex(pg, d, to_page):
        for i, t in enumerate(out[::-1]):
            yy = y-i*(size+30); w = d.textlength(t, font=f); d.rounded_rectangle((50, yy-8, 50+w+36, yy+size+16), 14, fill=(255, 245, 235), outline=col, width=3); d.text((68, yy), t, font=f, fill=col)
    return ex, len(out)


def step_pages():
    meta = json.load(open(WORK/"steps_meta.json")); TH = lambda k: str(WORK/"thumbs"/f"{k}.png")
    for m in meta:
        ex, n = notes_fn(m["notes"]); top = 1170-(n-1)*(26+30)-10; hh = max(480, top-215)
        f = OUT/f"step_{m['id'].replace('.', '_')}.png"
        C.page(f, m["bag"], m["id"], m["title"], str(WORK/"steps"/f"step_{m['id']}.png"), [(TH(k), lab, q) for k, lab, q in m["parts"]], m["caption"], cam=m["cam"], labels=[dict(l, color=tuple(l["color"])) if "color" in l else l for l in m["labels"]], sizes=(1500, hh), extra=ex)
        pages.append(dict(id=f"step_{m['id'].replace('.', '_')}", image=f.name, title=m["title"], caption=m["caption"], parts=[dict(name=lab, qty=q) for _, lab, q in m["parts"]]))


if __name__ == "__main__":
    cover(); depends(); bom("0_3", "0.3", "Buy", [[a, b, c, e] for a, b, c, e in [(r[0], r[1], r[2], r[3]) for r in T.BUY]], ["Item", "Qty", "Spec", "Source / note"], [540, 150, 470, 390], per_page=6)
    bom("0_4", "0.4", "Make", [[a, b, c, e] for a, b, c, e in [(r[0], r[1], r[2], r[3]) for r in T.MAKE]], ["Item", "Qty", "Spec", "How"], [560, 100, 600, 290], per_page=9)
    tools(); inserts(); lumber(); lumber_cut(); wiring_b(); stop_page(); lane_diagram(); plate_drawing(); power_pages()
    if "--steps" in sys.argv: step_pages()
    json.dump(pages, open(OUT/"pages.json", "w"), indent=1); print([p["id"] for p in pages])
