"""Belt-route schematic for page 5.4 (replaces the render step_5.4.png): full layout strip on top, the drive-pulley S-bend enlarged below, wrap angle computed from the CAD positions.  python rail_belt_diagram.py <work dir>"""
import sys, math, pathlib
from PIL import Image, ImageDraw
import compose as C
WORK = pathlib.Path(sys.argv[1]); W, H = 2700, 1500
im = Image.new("RGBA", (W, H), (255, 255, 255, 0)); d = ImageDraw.Draw(im); F = C.font
BELT = (30, 70, 160, 255); GR = (150, 155, 165, 255); OR = (255, 115, 20, 255); DK = (35, 35, 45, 255)
# --- CAD numbers (scene_rail.py): pulley (1972, -47), idlers (1942, -38) and (2002, -38), all 16 mm OD
r, s, h = 8.0, 30.0, 9.0
d_c = math.hypot(s, h); phi = math.atan2(h, s); a = math.acos(2*r/d_c)
wrap = 2*(math.pi/2 - (a - phi)); teeth = wrap/math.radians(18)
# --- top strip: x 0..2620 mm -> px 40..2660
X = lambda mm: mm-174; yb = 170
d.rounded_rectangle((X(214), yb+20, X(2834), yb+60), 6, fill=GR); d.text((X(260), yb+40), "4080 beam", font=F(30, False), fill=DK, anchor="lm")
d.rectangle((X(1950), yb-30, X(2250), yb+20), fill=(235, 236, 240, 255), outline=DK, width=3); d.text((X(2100), yb-5), "plate", font=F(30, False), fill=DK, anchor="mm")
d.line((X(274), yb, X(2774), yb), fill=BELT, width=8)
for x, t in ((244, "left clamp"), (2774, "right clamp")):
    d.rectangle((X(x), yb-18, X(x+30), yb+18), fill=OR, outline=DK, width=3); d.text((X(x+15)+(-10 if x < 1000 else 10), yb-60), t, font=F(44), fill=DK, anchor="lm" if x < 1000 else "rm")
d.ellipse((X(1930), yb-30, X(2015), yb+55), outline=OR, width=5); d.text((X(1972), yb-100), "pulley + 2 idlers", font=F(44), fill=DK, anchor="mm")
d.text((X(1310), yb-70), "belt: one run from clamp to clamp, 2.6 m", font=F(40, False), fill=BELT, anchor="mm")
# zoom lines
d.line((X(1930), yb+55, 330, 400), fill=OR, width=4); d.line((X(2015), yb+55, 2370, 400), fill=OR, width=4)
# --- detail panel
d.rounded_rectangle((300, 400, 2400, 1480), 30, outline=OR, width=5, fill=(255, 250, 244, 255))
sc = 22.0; cx, cy = 1350, 1130
def P(x, y): return (cx+x*sc, cy-y*sc)
B, Pu, A = (-s, h), (0.0, 0.0), (s, h)
def arc(c, a0, a1, n=60):
    return [P(c[0]+r*math.cos(a0+(a1-a0)*i/n), c[1]+r*math.sin(a0+(a1-a0)*i/n)) for i in range(n+1)]
t1 = phi+a                                   # tangent angle on idler B (clockwise over the top, from 90 deg down to t1)
arcA = [P(A[0]+r*math.cos(t), A[1]+r*math.sin(t)) for t in [ (math.pi - t1) + (math.pi/2 - (math.pi - t1))*i/60 for i in range(61)]]
path = [P(-46, h+r)] + arc(B, math.pi/2, t1) + arc(Pu, t1+math.pi, 2*math.pi-t1) + arcA + [P(46, h+r)]
for c, rr, col in ((B, r, GR), (Pu, r, (200, 205, 215, 255)), (A, r, GR)):
    x, y = P(*c); d.ellipse((x-rr*sc, y-rr*sc, x+rr*sc, y+rr*sc), fill=col, outline=DK, width=4)
# 20 teeth ticks on the drive pulley, wrapped teeth highlighted
x0, y0 = P(*Pu)
for k in range(20):
    ang = math.radians(18*k+9); on = math.radians(180)+ (t1-math.pi) <= 0
    deg = (math.degrees(ang)) % 360; lo = math.degrees(t1+math.pi); hi = math.degrees(2*math.pi-t1)
    col = OR if lo <= deg <= hi else DK
    d.line((x0+(r*sc-14)*math.cos(ang), y0-(r*sc-14)*math.sin(ang), x0+(r*sc+16)*math.cos(ang), y0-(r*sc+16)*math.sin(ang)), fill=col, width=7)
d.line(path, fill=BELT, width=16, joint="curve")
for c, t in ((B, "idler B"), (A, "idler A")):
    x, y = P(*c); d.text((x, y-r*sc-70), t, font=F(46), fill=DK, anchor="mm")
d.text((x0, y0+r*sc+95), "drive pulley, 20 teeth", font=F(46), fill=DK, anchor="mm")
d.text((x0, y0+8), "20T", font=F(40, False), fill=DK, anchor="mm")
d.text((1350, 450), "Belt weaves over idler B, under the drive pulley, over idler A (S-bend). Not to scale.", font=F(44), fill=DK, anchor="mm")
d.text((1350, 510), f"As modelled (idlers 30 mm apart, 9 mm off the pulley line): wrap {math.degrees(wrap):.0f} deg = {teeth:.1f} teeth", font=F(44), fill=(200, 30, 30, 255), anchor="mm")
d.text((1350, 570), "Rule: at least 6 teeth (108 deg). OPEN: move both idlers 6 mm farther out (15 mm) or pick another pulley.", font=F(40, False), fill=(200, 30, 30, 255), anchor="mm")
im.save(WORK/"steps"/"step_5.4.png"); print(f"wrap {math.degrees(wrap):.1f} deg, {teeth:.2f} teeth")
