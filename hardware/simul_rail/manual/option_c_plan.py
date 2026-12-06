"""Plan-view figure for option C (docs/simul_rail_option_c_plan.png): plate, rails, servo, arm base and its 4 M5 bolts, pan sector, folded park pose, camera mast and crossbar, Pi box. Plate coordinates in mm, +x right, +y up.  python3 option_c_plan.py <out.png>"""
import sys, math
from PIL import Image, ImageDraw, ImageFont
S = 1.5; X0, Y0 = -420, 330; W, H = int(((380-X0))*S), int((2*Y0)*S)+60      # x -400..380, y -330..330
im = Image.new("RGB", (W, H), "white"); d = ImageDraw.Draw(im)
F = lambda n, b=False: ImageFont.truetype("/usr/share/fonts/truetype/noto/NotoSans-%s.ttf" % ("Bold" if b else "Regular"), n)
P = lambda x, y: ((x-X0)*S, (Y0-y)*S+30)
def rect(x0, y0, x1, y1, fill=None, outline=(30, 30, 40), w=2):
    y0, y1 = min(y0, y1), max(y0, y1); x0, x1 = min(x0, x1), max(x0, x1); a = P(x0, y1); b = P(x1, y0); d.rectangle((a[0], a[1], b[0], b[1]), fill=fill, outline=outline, width=w)
def txt(x, y, s, f=F(15), fill=(30, 30, 40), anchor="mm"): d.text(P(x, y), s, font=f, fill=fill, anchor=anchor)
# boards beyond the plate clearance
for sg in (-1, 1):
    rect(-390, sg*75, 370, sg*325 if sg > 0 else sg*325, fill=(247, 238, 220), outline=(200, 170, 120), w=1)
    txt(-270, sg*200, "boards: near edge 75 mm from the beam line" if sg > 0 else "boards (other row)", F(16), (150, 110, 60))
# pan sector of the arm (+-120 deg about +x, pan axis at x = 48), reach about 450 mm
cx, cy = P(48, 0); Rr = 450*S
d.pieslice((cx-Rr, cy-Rr, cx+Rr, cy+Rr), -120, 120, fill=(225, 238, 252), outline=(120, 160, 210), width=2)
txt(250, 120, "arm sweep: pan -115 to +120 deg about +x", F(15), (60, 100, 160))
txt(-250, 230, "dead zone behind 120 deg", F(15), (120, 120, 130))
# beam rails and plate
for sg in (-1, 1): rect(-390, sg*60-10, 370, sg*60+10, fill=(150, 155, 165), outline=(60, 60, 70))
rect(-150, -70, 150, 70, fill=(235, 236, 240), outline=(20, 20, 30), w=3); txt(100, -62, "plate 300 x 140", F(14))
for dx in (-132, -106, -80, -54, -28, -2, 34, 60, 86):
    for sg in (-1, 1): a = P(dx, sg*50); d.ellipse((a[0]-5, a[1]-5, a[0]+5, a[1]+5), fill=(40, 40, 50))
# servo cradle and belt
rect(-140, -24, -80, 14, fill=(255, 140, 40), outline=(120, 60, 0)); txt(-110, -5, "servo", F(13))
# arm base: 4 M5 bolts, footprint
rect(-5, -55, 140, 55, fill=None, outline=(200, 40, 40), w=2); txt(70, 62, "arm base footprint (assumed 145 x 110)", F(13), (200, 40, 40))
for x, y in ((119.2, 35.0), (119.2, -35.0), (17.2, 40.0), (17.2, -40.0)): a = P(x, y); d.ellipse((a[0]-6, a[1]-6, a[0]+6, a[1]+6), fill="white", outline=(200, 40, 40), width=3)
txt(70, 12, "arm base: 4 M5 BOLTS", F(14, True), (200, 40, 40)); txt(70, -4, "through the plate", F(13), (200, 40, 40)); txt(70, -20, "(no C-clamps)", F(13, True), (200, 40, 40))
a = P(48, 0); d.line((a[0]-8, a[1], a[0]+8, a[1]), fill=(0, 0, 0), width=2); d.line((a[0], a[1]-8, a[0], a[1]+8), fill=(0, 0, 0), width=2); txt(48, -18, "pan axis", F(12))
# folded park pose
rect(-12, -70, 368, 70, fill=None, outline=(120, 120, 130), w=1); txt(300, 30, "folded park pose", F(12), (120, 120, 130))
# mast bracket, post, crossbar, cameras, Pi box
rect(-215, -40, -150, 40, fill=(220, 225, 235), outline=(40, 60, 120), w=2); txt(-183, -52, "bracket", F(12), (40, 60, 120))
for y in (50, -50):
    a = P(-144, y); d.ellipse((a[0]-4, a[1]-4, a[0]+4, a[1]+4), fill="white", outline=(40, 60, 120), width=2)
rect(-202.5, -12.5, -177.5, 12.5, fill=(40, 60, 120), outline=(10, 20, 60)); txt(-190, 0, "mast", F(12), "white")
rect(-200, -85, -180, 85, fill=(90, 110, 160), outline=(10, 20, 60), w=2); txt(-170, 92, "cross arm z 700", F(12), (40, 60, 120))
for sg in (-1, 1): rect(-365, sg*75-10, -200, sg*75+10, fill=(90, 110, 160), outline=(10, 20, 60), w=2)
for x in (-365, -215):
    for y in (75, -75): a = P(x, y); d.rectangle((a[0]-8, a[1]-8, a[0]+8, a[1]+8), fill=(20, 140, 90), outline=(0, 60, 40), width=2)
txt(-290, 100, "4 cameras at y = +-75 (outside the arm band): 0 of 18 rays blocked", F(12), (0, 90, 60))
rect(-212, -28, -156, 28, fill=None, outline=(40, 60, 120), w=1); txt(-184, 20, "Pi box", F(11), (40, 60, 120))
# scale bar and axes
a = P(-380, -312); b = P(-280, -312); d.line((a[0], a[1], b[0], b[1]), fill=(0, 0, 0), width=3); txt(-330, -300, "100 mm", F(13))
d.text((10, 6), "Option C plan view (plate coordinates, mm; DRAFT, estimates): clearances: mast bracket to the nearest base bolt 167 mm, to the base footprint 145 mm", font=F(14, True), fill=(30, 30, 40))
im.save(sys.argv[1]); print(im.size)
