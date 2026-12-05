"""Figures for the option D manual: truck cross-section and plan layout (docs/simul_rail_option_d.png).  python3 option_d_figs.py <out.png>"""
import sys, math
from PIL import Image, ImageDraw, ImageFont
F = lambda n, b=False: ImageFont.truetype("/usr/share/fonts/truetype/noto/NotoSans-%s.ttf" % ("Bold" if b else "Regular"), n)
im = Image.new("RGB", (1600, 1050), "white"); d = ImageDraw.Draw(im)
# (1) cross-section of a truck on the tube, looking along the tube: scale 7 px/mm
S = 6.0; cx, cy = 400, 330
P = lambda y, z: (cx+y*S, cy-z*S)
d.text((20, 10), "1. Truck on the tube, looking along the tube (mm)", font=F(26, True), fill=(30, 30, 40))
d.line((40, cy+32*S, 780, cy+32*S), fill=(150, 110, 60), width=6); d.text((60, cy+32*S-26), "table", font=F(20), fill=(150, 110, 60))
a = P(0, 0); d.ellipse((a[0]-11.7*S, a[1]-11.7*S, a[0]+11.7*S, a[1]+11.7*S), outline=(60, 60, 70), width=4, fill=(215, 218, 225)); d.text(a, "EMT 23.4", font=F(16), fill=(30, 30, 40), anchor="mm")
outline = [(-38, 38), (38, 38), (38, -10), (25, -30), (-25, -30), (-38, -10)]; d.polygon([P(*p) for p in outline], outline=(200, 90, 20), width=3)
for deg, c in ((90, (30, 120, 220)), (210, (30, 120, 220)), (330, (30, 120, 220))):
    th = math.radians(deg); u = (math.cos(th), math.sin(th)); t = (-math.sin(th), math.cos(th))
    r0, r1 = 11.7, 33.7; pts = [P(u[0]*r0+t[0]*s*3.5, u[1]*r0+t[1]*s*3.5) for s in (-1, 1)]+[P(u[0]*r1+t[0]*s*3.5, u[1]*r1+t[1]*s*3.5) for s in (1, -1)]
    d.polygon(pts, fill=c, outline=(10, 40, 100)); q = P(u[0]*22.7, u[1]*22.7); d.ellipse((q[0]-4, q[1]-4, q[0]+4, q[1]+4), fill="white", outline=(10, 40, 100), width=2)
d.text(P(0, 41), "plywood platform, 4 x M5", font=F(18), fill=(30, 30, 40), anchor="mm"); d.text((400, 575), "3 bearings per row, 2 rows 36 mm apart; M8 axles on the tangent", font=F(17), fill=(30, 60, 140), anchor="mm")
d.text((830, 10), "2. Plan view (mm, plate and table, not to scale in x)", font=F(26, True), fill=(30, 30, 40))
# (2) plan: x along the rails 0..3050 -> px 840..1560 ; y +-250
sx = 720/3050.0; ox = 840; oy = 330; sy = 0.62
X = lambda x: ox+x*sx; Y = lambda y: oy-y*sy
for sg in (-1, 1):
    ya, yb = sorted((Y(sg*100), Y(sg*300))); d.rectangle((X(0), ya, X(3050), yb), outline=(200, 170, 120), fill=(247, 238, 220))
    d.rectangle((X(0), Y(sg*60)-3, X(3050), Y(sg*60)+3), fill=(120, 125, 135))
d.text((X(1500), Y(200)), "boards: near edge 100 mm from the beam line (rails at +-60)", font=F(18), fill=(150, 110, 60), anchor="mm")
for i in range(8):
    x = 150+i*(2750/7.0)
    for sg in (-1, 1): d.rectangle((X(x)-2, Y(sg*60)-6, X(x)+2, Y(sg*60)+6), fill=(200, 90, 20))
pc = 1200; d.rectangle((X(pc-225), Y(130), X(pc+225), Y(-130)), fill=(235, 236, 240), outline=(20, 20, 30), width=3); d.text((X(pc), Y(143)), "platform 450 x 260 (3/4 plywood)", font=F(17), fill=(30, 30, 40), anchor="mm")
for dx in (-150, 150):
    for sg in (-1, 1): d.rectangle((X(pc+dx)-8, Y(sg*60)-8, X(pc+dx)+8, Y(sg*60)+8), fill=(30, 120, 220), outline=(10, 40, 100), width=2)
d.text((X(pc), Y(-143)), "4 trucks (2 per rail, 300 apart)", font=F(17), fill=(30, 60, 140), anchor="mm")
d.line((X(60), Y(0), X(2990), Y(0)), fill=(30, 70, 160), width=3); d.text((X(2200), Y(14)), "GT2 belt, clamped at both ends", font=F(17), fill=(30, 70, 160), anchor="mm")
for x in (20, 3030): d.rectangle((X(x)-4, Y(95), X(x)+4, Y(-95)), fill=(60, 60, 70))
d.text((X(60), Y(-60)), "end stops", font=F(17), anchor="lm")
d.rectangle((X(pc-60), Y(40), X(pc+60), Y(-40)), outline=(200, 40, 40), width=2); d.text((X(pc), Y(-52)), "arm base", font=F(15), fill=(200, 40, 40), anchor="mm")
d.rectangle((X(pc-215), Y(100), X(pc-165), Y(-100)), outline=(40, 60, 120), width=2); d.text((X(pc-300), Y(0)), "camera mast", font=F(15), fill=(40, 60, 120), anchor="mm")
d.rectangle((X(500)+0, Y(-6), X(2200), Y(6)), outline=(30, 140, 60)) if False else None
y = 640
for t in ("Heights (mm above the table): tube axis 32, tube bottom 20 above the table, truck top 70, platform underside about 72, platform top about 91 (the arm base is 29 mm higher than on option A or C: 62).",
          "Rails: 2 x 3/4 in EMT, 10 ft, clips every 400 mm. Guide rail (+y): trucks bolted on. Support rail (-y): trucks on slotted M5 holes (float in y +-3 mm) so two tubes that are not parallel cannot bind.",
          "Near edge: rails at +-60 plus the truck's 38 mm half width = 98: the boards' near edge must be at least 100 mm from the beam line (A and C: 75 mm): +25 mm for the reach agent to check.",
          "Belt runs between the rails at table level; the servo sits on the platform with its shaft down through the plywood to the printed pulley below; end stops clamp onto the tubes at both ends (homing by stall)."):
    words = t.split(); line = ""; yy = y
    for w in words:
        if d.textlength(line+" "+w, font=F(21)) > 1500: d.text((40, yy), line, font=F(21), fill=(30, 30, 40)); yy += 28; line = w
        else: line = (line+" "+w).strip()
    d.text((40, yy), line, font=F(21), fill=(30, 30, 40)); y = yy+44
im.save(sys.argv[1])
