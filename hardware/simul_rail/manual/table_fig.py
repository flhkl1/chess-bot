"""One-page drawing of the merged table (other plan's 92-1/4 x 47-3/4 in nailed 2x4 frame + our rail): plan and side view, inches. python3 table_fig.py <out.png>"""
import sys
from PIL import Image, ImageDraw, ImageFont
F = lambda n, b=False: ImageFont.truetype("/usr/share/fonts/truetype/noto/NotoSans-%s.ttf" % ("Bold" if b else "Regular"), n)
W, H = 2000, 1500; im = Image.new("RGB", (W, H), "white"); d = ImageDraw.Draw(im)
INK = (30, 30, 40); WOOD = (236, 214, 170); WOODE = (150, 110, 60); STEEL = (110, 120, 135); BLUE = (30, 110, 210); RED = (200, 40, 40); GRN = (30, 140, 60)
d.text((40, 20), "Table + rail: merged drawing (inches; 4 x 8 ft OSB top on the nailed 2x4 frame, EMT rails and stringers added)", font=F(32, True), fill=INK)
S = 17.0; ox, oy = 100, 150                       # plan: px per inch; x along the table, y across
X = lambda x: ox+(x+1.75)*S; Y = lambda y: oy+y*8.0
d.text((ox, oy-45), "PLAN (OSB drawn transparent; across-the-table scale is half the along scale)", font=F(24, True), fill=INK)
d.rectangle((X(-1.75), Y(0), X(94.0), Y(47.75)), outline=WOODE, width=3); d.text((X(70), Y(-1.5)), "OSB 47-3/4 x 95-3/4, one piece, 1-3/4 in past the frame at each end", font=F(18), fill=WOODE, anchor="mm") if False else None
# frame
for y0 in (0, 47.75-1.5): d.rectangle((X(0), Y(y0), X(92.25), Y(y0+1.5)), fill=WOOD, outline=WOODE, width=2)           # rails
for xj in (0.75, 30.25, 62.0, 91.5):                                                                                  # joists (end joists at the ends)
    d.rectangle((X(xj-0.75), Y(1.5), X(xj+0.75), Y(46.25)), fill=WOOD, outline=WOODE, width=2)
cy = 47.75/2.0; ys = 41/25.4                                                                                          # rail lines at +-41 mm
stv = [(1.5, 29.5), (31.0, 61.25), (62.75, 90.75)]
for sg in (-1, 1):
    for a, b in stv: d.rectangle((X(a), Y(cy+sg*ys-0.75), X(b), Y(cy+sg*ys+0.75)), fill=(200, 225, 245), outline=(40, 90, 160), width=2)   # stringers on edge
    d.rectangle((X(0), Y(cy+sg*ys)-3, X(92.0), Y(cy+sg*ys)+3), fill=STEEL)                                          # EMT tube
for xm in (70, 420, 768, 1170, 1575, 1950, 2272):
    for sg in (-1, 1): d.rectangle((X(xm/25.4-0.8), Y(cy+sg*ys)-6, X(xm/25.4+0.8), Y(cy+sg*ys)+6), fill=GRN, outline=(10, 70, 30))      # saddles
legs = [(1.5, 1.5), (1.5, 44.75-0.0), (89.25, 1.5), (89.25, 44.75)]
for lx, ly in ((0.0+1.5, 1.5), (0.0+1.5, 47.75-1.5-3.5), (92.25-1.5-1.5, 1.5), (92.25-1.5-1.5, 47.75-1.5-3.5)):
    d.rectangle((X(lx), Y(ly), X(lx+1.5), Y(ly+3.5)), fill=(120, 110, 100), outline=INK, width=2)                        # 4 corner legs (3.5 in against the rail)
for lx, ly in ((3.0, 5.0), (3.0, 42.75), (89.25-1.0, 5.0), (89.25-1.0, 42.75)):
    pass
for (x0, y0, x1, y1) in ((3.0, 3.0, 3.0+0.0, 3.0),):
    pass
for sx, sy, ex, ey in ((1.5, 5.0, 4.0, 1.5), (1.5, 42.75, 4.0, 46.25), (90.75, 5.0, 88.25, 1.5), (90.75, 42.75, 88.25, 46.25)):
    pass
# knee braces: leg to end joist (plan view, in the plane of the joist, shown as short diagonals under the top)
for sg, xb in ((1, 1.5), (-1, 90.75)):
    for yy in (5.0, 42.75):
        d.line((X(xb+(0 if sg > 0 else 0)), Y(yy), X(xb+sg*6.5), Y(yy+(6.5 if yy < 20 else -6.5))), fill=RED, width=4)
# platform
pc = 46.0; d.rectangle((X(pc-8.9), Y(cy-3.0), X(pc+8.9), Y(cy+3.0)), outline=INK, width=3, fill=(235, 236, 240)); d.text((X(pc), Y(cy+6.0)), "platform 450 x 150 mm", font=F(16), fill=INK, anchor="mm")
d.text((X(46), Y(cy-6.5)), "rail line = table centre line; EMT tubes at +-41 mm (1.6 in)", font=F(18), fill=(30, 70, 140), anchor="mm")
for i, (x, lab) in enumerate(((0.75, "end joist"), (30.25, "joist"), (62.0, "joist"), (91.5, "end joist"))): d.text((X(x), Y(48.7)), lab+"\nx = %g" % x, font=F(15), fill=INK, anchor="ma")
# legend
lx, ly = 100, 612
for i, (col, txt) in enumerate(((WOOD, "2x4 frame on edge: 2 rails, 4 joists (end joists at x = 0 and 91-1/2, others at 30-1/4 and 62)"), ((200, 225, 245), "NEW: 2 stringer lines (3 pieces each, 28 / 30-1/4 / 28 in, on edge between the joists), centred under the tubes"),
                              (STEEL, "NEW: 2 EMT tubes 3/4 in, cut to 92 in, one piece each, no coupling"), (GRN, "NEW: 7 printed saddles per tube at x = 2.8, 16.5, 30.25 (on joist), 46.1, 62 (on joist), 76.8, 89.4 in (screws land on a stringer or a joist)"),
                              ((120, 110, 100), "4 corner legs 29-1/2 in (no middle legs: the tube is one piece)"), (RED, "4 knee braces 15 in from the legs' spare length (the 8-board version); an 8-brace version adds the long-side ones"))):
    d.rectangle((lx, ly+i*34, lx+30, ly+i*34+22), fill=col, outline=INK); d.text((lx+44, ly+i*34), txt, font=F(20), fill=INK)
# side view
sx0, sy0 = 100, 1280                                    # floor line
S2 = 17.0; Xs = lambda x: sx0+(x+1.75)*S2; Zs = lambda z: sy0-z*12.0
d.text((100, 830), "SIDE VIEW (heights at 0.7 x scale)", font=F(24, True), fill=INK)
d.line((60, sy0, 1800, sy0), fill=(120, 120, 120), width=3); d.text((70, sy0+6), "floor", font=F(18), fill=(100, 100, 100))
for lx0 in (1.5, 89.25): d.rectangle((Xs(lx0), Zs(29.5), Xs(lx0+1.5), Zs(0)), fill=(120, 110, 100), outline=INK, width=2)
d.rectangle((Xs(0), Zs(29.5), Xs(92.25), Zs(26.0)), fill=WOOD, outline=WOODE, width=2); d.text((Xs(46), Zs(27.7)), "rail 2x4 on edge (3-1/2 in)", font=F(15), fill=INK, anchor="mm")
d.rectangle((Xs(-1.75), Zs(29.9375), Xs(94.0), Zs(29.5)), fill=(190, 150, 90), outline=WOODE, width=2); d.text((Xs(46), Zs(20)), "OSB 7/16 in on top (29-15/16 in); legs 29-1/2 in; rail 2x4 on edge flush under the OSB", font=F(16), fill=WOODE, anchor="mm")
for a, b in ((0.0, 1.5), (29.5, 31.0), (61.25, 62.75), (90.75, 92.25)): d.rectangle((Xs(a), Zs(29.5), Xs(b), Zs(26.0)), fill=(200, 160, 100), outline=WOODE)
for a, b in stv: d.rectangle((Xs(a), Zs(29.5), Xs(b), Zs(26.0)), outline=(40, 90, 160), width=2)
z0 = 29.9375; tz = z0+30/25.4
d.line((Xs(0), Zs(tz), Xs(92.0), Zs(tz)), fill=STEEL, width=8)
for xm in (70, 420, 768, 1170, 1575, 1950, 2272): d.rectangle((Xs(xm/25.4-0.8), Zs(tz+0.46), Xs(xm/25.4+0.8), Zs(z0)), fill=GRN)
d.rectangle((Xs(pc-8.9), Zs(z0+62/25.4), Xs(pc+8.9), Zs(z0+62/25.4-0.72)), fill=(235, 236, 240), outline=INK, width=3)
for tx in (pc-2.95, pc+2.95): d.rectangle((Xs(tx-1.26), Zs(tz+0.55), Xs(tx+1.26), Zs(tz-0.55-0.3)), fill=BLUE, outline=(10, 40, 100))
d.text((Xs(pc), Zs(z0+62/25.4+2.2)), "platform top 62 mm above the table top (trucks at +-75 mm)", font=F(18), fill=INK, anchor="mm")
d.text((Xs(8), Zs(tz+3.0)), "tube axis 30 mm above the top", font=F(16), fill=(70, 80, 100))
d.line((Xs(94.8), Zs(29.9375), Xs(94.8), Zs(0)), fill=INK, width=2); d.text((Xs(95.2), Zs(15)), "29-15/16", font=F(16), fill=INK)
d.text((100, 1340), "Boards fit 48 in: rail line to board edge 75 mm, board 508 mm (20 in), 26.6 mm left at the outer edge. Sheet stays whole (hire the 10 ft flatbed): no transport cuts.", font=F(22), fill=INK)
d.text((100, 1380), "Sway (nailed, estimate, 50 N push): 6 legs as drawn by the other plan 5.9 mm; 4 legs 8.8 mm; + 4 end braces 0.5 mm across / 8.8 mm along; + 8 braces 0.5 / 0.1 mm.", font=F(22), fill=INK)
d.text((100, 1420), "Platform roll K (est.): bare OSB about 500 N.m/rad (too soft); with the stringers about 2,000 (the ceiling with a rigid table is 2,570).  DRAFT.", font=F(22), fill=INK)
im.save(sys.argv[1])
