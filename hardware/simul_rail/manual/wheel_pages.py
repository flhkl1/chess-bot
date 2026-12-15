"""PNG pages of the OPTION A (V-wheel) manual.  RAIL_WORK=<workA> python wheel_pages.py <out dir> [--steps]
Reuses the helpers of rail_pages.py (table, para, base, text_page, bom, inserts, lumber, ...) with the option A text (wheel_content.py)."""
import json, sys, pathlib, math
import compose as C
import rail_pages as RP
import wheel_content as W
import rail_content as TB
import rail_common as R
from PIL import Image, ImageDraw
RP.T = W; RP.WORK = R.WORK; F = C.font; pages = RP.pages; base, para, card, draft_bar, save, table, text_page = RP.base, RP.para, RP.card, RP.draft_bar, RP.save, RP.table, RP.text_page
M = W.M


def cover():
    pg = Image.new("RGB", (C.W, C.H), "white"); d = ImageDraw.Draw(pg)
    d.rectangle((0, 0, C.W, 190), fill=C.RED); d.text((C.W//2, 62), "DRAFT: not final, not verified on hardware", font=F(56), fill="white", anchor="mm")
    d.text((C.W//2, 134), "Open: wheel bench test (#229), station positions (#345, #315), cable route, arm base hold-down (#61)", font=F(28, False), fill="white", anchor="mm")
    d.text((70, 235), "Simul rail", font=F(100), fill=C.DARK); d.text((70, 350), "Option A: V-wheels on two 2040 beams, on top of a 2x4 deck", font=F(50), fill=C.ORANGE)
    ov = R.WORK/"steps"/"step_6.3.png"
    if ov.exists():
        im, flat = C.load_rgba(str(ov)); cb = C.crop_box(im, 20); t = flat.crop(cb); s = min(1500/t.width, 640/t.height); t = t.resize((int(t.width*s), int(t.height*s)), Image.LANCZOS); pg.paste(t, ((C.W-t.width)//2, 440))
        d.text((C.W//2, 1130), "deck of 2x4s, two V-slot beams, 18-wheel carriage on a belt, chain tray", font=F(28, False), fill=(110, 110, 120), anchor="mm")
    bags = [("0", "Parts, tools, bench test"), ("1", "The 2x4 deck"), ("2", "The two beams"), ("3", "Plate and wheels"), ("4", "Carriage on the beams"), ("5", "Belt drive (STS3215)"), ("6", "Hard stops and cables"), ("7", "Power-on, homing, tests"), ("!", "STOP: hazards"), ("B", "Appendix: option B (MGN15H)")]
    for i, (n, tx) in enumerate(bags):
        x = 70+(i % 3)*500; yy = 1180+(i//3)*70
        d.ellipse((x, yy, x+54, yy+54), fill=C.RED if n == "!" else C.ORANGE); d.text((x+27, yy+27), n, font=F(30), fill="white", anchor="mm"); d.text((x+70, yy+27), tx, font=F(27), fill=C.DARK, anchor="lm")
    d.text((C.W//2, 1500), "Everything goes ON TOP of the deck: no slot through it, no work under it.", font=F(34, False), fill=(90, 90, 100), anchor="mm"); save(pg, "cover", "Simul rail option A build manual (draft)", "Draft.")


def stiffness():
    pg, d = base("0.2", "Bag 0 · Read first", "Is it stiff enough? The numbers")
    y = 225
    for t in ("Need: roll stiffness K of at least 7,500 N.m/rad (about 1 mm of tip stability for a 15 N.m swing; docs/SIMUL_RAIL.md 3f). K = N x k x Lc^2: N wheels, k = stiffness of ONE wheel's whole load path (contact + V-slot wall + M5 axle) in the roll direction, Lc = 50 mm (contact on the beam's inner face).",
              "k is NOT known. The doc assumes 0.03 to 0.2 N/um. Rough estimates: Hertz contact of a POM wheel on aluminium about 3 N/um at 50 N preload; the M5 axle 26 mm from the plate only 0.69 N/um sideways; the V-slot wall unknown. So the real k is probably 0.2 to 0.6 and the bench test (page 0.7) measures it.",
              "Why the pinch layout counts ALL wheels: each wheel is pressed sideways by its eccentric into the 45 degree groove of the beam's inner face; preload keeps all wheels engaged on both beams, so every wheel adds (the doc's rows count only the compressed side: shown in the last row)."):
        y = para(d, "• "+t, 40, y, F(25, False), C.W-80)+6
    rows = []
    for r in M.table((0.03, 0.1, 0.2, 0.5)): rows.append([r["name"].split("  <-")[0], str(r["N"]), *[f"{k:,}" for k in r["K"]], f"{r['kmin']}"])
    rows.append(["doc convention, chosen layout (9 wheels, lever 50)", "9", *[f"{round(M.K_doc(9, k, 0.05)):,}" for k in (0.03, 0.1, 0.2, 0.5)], f"{M.TARGET/(9*1e6*0.0025):.3f}"])
    y = table(d, 30, y+4, ["Layout", "N", "K at 0.03", "0.1", "0.2", "0.5", "k needed (N/um)"], rows, [610, 70, 190, 160, 160, 160, 190], fs=24)+10
    for t in ("CHOSEN: 9 wheels per beam, beams 120 mm apart (L = 60), plate 300 x 140, SOLID POLYCARBONATE wheels, 40 N sideways preload each (set by the bench test, pages 0.7 and 0.7b). Pass line k of at least 0.22 N/um (0.17 needed at rest + 30 percent margin). At k = 0.2: K = 9,000, tip shift 0.8 mm per 15 N.m swing. If the measured k is under 0.17 the wheels cannot meet the target: MGN15H rails in the same beams (about +$240, appendix B).",
              "FREE BODY: a wheel pressed sideways with P into the 90 degree groove holds a vertical force of either sign up to P (then one flank unloads). All 18 wheels (Lc = 50 mm) share the roll couple, F = M / (18 x 0.05) each. The near-side flank unloads first: M_u = 18 Lc P - W Lc = 0.9 P - 1.85 N.m (W = 37 N): 25.1 N.m at 30 N, 29.6 at 35, 34.1 at 40, 52.1 at 60. (The earlier draft counted 9 wheels: wrong.)",
              "PRELOAD with margin: at 40 N the 15 N.m swing is at 44 percent of M_u and the 29 N.m stall at 85 percent; far-wheel force change at the swing 16.7 N of 40 N, K retains about 98 percent (Hertz load^(1/3), an assumption). 35 N is the floor (stall at 98 percent); 30 N puts the swing at 60 percent and the stall past unload (115 percent: K 64 percent). 40 N costs about 7 N of rolling friction (60 N: 11 N). Below 35 N use k of 0.33 as the pass line.",
              "Levers used, cheapest first: more wheels (6 to 9 per beam), beams 120 apart instead of 90, sideways preload keeping both beams engaged, stiff axles (M5 8.8, short standoff). Not possible: a wider plate (boards), 12 wheels per beam (base lugs)."):
        y = para(d, "• "+t, 40, y, F(24, False), C.W-80, fill=C.RED if t.startswith("CHOSEN") else C.DARK)+5
    draft_bar(d); save(pg, "0_2", "Is it stiff enough? The numbers", "K = N x k x Lc^2; 40 N preload; pass line k 0.22 N/um; measure it first.")


def bench():
    pg, d = base("0.7", "Bag 0 · Do this BEFORE buying the full set", "Bench test: 4 wheels on two short pieces")
    sc = 2.4; ox, oy = 60, 300
    d.rectangle((ox, oy, ox+380*sc, oy+20*sc), fill=(205, 210, 220), outline=C.DARK, width=3); d.rectangle((ox, oy+120*sc, ox+380*sc, oy+140*sc), fill=(205, 210, 220), outline=C.DARK, width=3)
    d.rectangle((ox+110*sc, oy+8*sc, ox+270*sc, oy+132*sc), fill=(235, 236, 240), outline=C.DARK, width=3)
    for dx in (140, 240):
        for yy in (28, 112): d.ellipse((ox+dx*sc-12*sc, oy+yy*sc-12*sc, ox+dx*sc+12*sc, oy+yy*sc+12*sc), fill=C.DARK)
    d.line((ox+190*sc, oy+70*sc, ox+190*sc, oy+150*sc), fill=C.ORANGE, width=12); d.text((ox+190*sc+24, oy+156*sc), "stick, 0.5 m across the plate (along y); weights from the table", font=F(24), fill=C.ORANGE, anchor="lm")
    d.text((ox+190*sc, oy-24), "two 380 mm offcuts 100 mm apart, clamped; plate 160 x 140, 4 wheels", font=F(26), fill=C.DARK, anchor="mm")
    y = 690
    for t in ("MINIMUM PURCHASE FIRST (about $40): one 10-pack of 24 mm SOLID POLYCARBONATE V-wheels, one pack of eccentric spacers, 4 x M5x60 bolts with standoffs and nuts, two pieces of 2040 V-slot (the two 380 mm offcuts of the beam order, or buy 1 bar and cut it). Build: plate from 12 mm plywood 160 x 140 (0.5 kg), 4 wheel holes at x = 140 and 240 mm (52 mm apart), y = +-38 mm; same stack as page 3.2.",
              "TWO PRELOADS, 3 LOADS EACH. The rig's unload moment is 4 wheels x 50 mm x P - 4.9 N x 0.05 m = 0.2 P - 0.25 N.m. Set the preload by it: add weight on the 0.5 m stick until a far-side wheel lets a sheet of paper under the plate or the dial jumps (that is the unload point, +-15 percent), and turn the eccentrics until it happens at the table value. Then load to 25 / 44 / 75 percent of it (44 percent is the real carriage's swing at 40 N) and read the dial at the tip 0.5 m out, 3 repeats. Secant K4 = M / theta, theta = shift / 0.5 m; per wheel k = K4 / (4 x 0.05^2); full layout K = 4.5 x K4."):
        y = para(d, "• "+t, 60, y, F(23, False), C.W-120)+4
    rows = [["30 N", "5.75 N.m = 1.17 kg", "0.29 / 0.52 / 0.88 kg", "0.58 mm", "over 0.74 mm"], ["40 N (if 30 fails, 60 passes)", "7.75 N.m = 1.58 kg", "0.40 / 0.70 / 1.19 kg", "0.78 mm", "over 1.00 mm"], ["60 N", "11.76 N.m = 2.40 kg", "0.60 / 1.05 / 1.80 kg", "1.18 mm", "over 1.52 mm"]]
    y = table(d, 30, y+4, ["Preload", "rig unload (on the stick)", "25 / 44 / 75 percent", "PASS at 44 percent", "FAIL (k under 0.17)"], rows, [270, 360, 400, 250, 260], fs=23)+6
    for t in ("PASS at a preload = tip shift at the 44 percent load at or under the table value (k at least 0.22) AND the 75 percent secant not more than 25 percent below the 25 percent one (no softening: the far flanks must not unload before the real swing). Between the two: marginal (k 0.17 to 0.22): more preload or shorter standoff, retest. Fail at 60 N: MGN15H rails in the same beams (+$240).",
              "CHOOSE the lightest preload that passes, but not under 35 N (the real stall is then at 98 percent of unload): 30 N only if you accept the stall past unload (115 percent). Then run the 24 h hold at the chosen preload (next page). Send the shifts, the unload weights and a photo to #229."):
        y = para(d, "• "+t, 60, y, F(23, False), C.W-120)+4
    draft_bar(d); save(pg, "0_7", "Bench test: 4 wheels on two short pieces", "Two preloads, three loads each; pass at the 44 percent point, no softening.")

def bench2():
    text_page("0_7b", "0.7b", "Bag 0 · Do this BEFORE buying the full set", "Bench test: hold 24 hours, keep it tight", [
        ("Creep: the carriage sits parked for long stretches",),
        "Polymer wheels flat-spot and lose preload under sustained load, more so at higher preload (a reason to run the lightest preload that passes). Wheel material: SOLID POLYCARBONATE V-wheels, not Delrin/POM (assumption: polycarbonate creeps less; no datasheet was compared here: check the listing, and if only POM is available test POM too).",
        "HOLD STEP (24 h) at the CHOSEN preload: after the passing run, leave the rig assembled at that preload with the load off, parked in one place. After 24 h: (1) the unload weight again (more than 10 percent lower = preload loss: retry at the next preload up, or accept the re-tension routine below), (2) repeat the 44 percent load: k must still be 0.22 or more, (3) check each wheel for a flat spot under the contact line (turn it by hand: a bump or a click is a flat).",
        "Decide: if the preload falls more than 10 percent in a day it will not hold over 40 days of parking: use MGN15H rails (+$240).",
        ("Maintenance of the real carriage",),
        "Eccentric re-tension check every 100 games (about 4 days at the 25 games per day of the 40-day plan), and before a run after the carriage sat more than 3 days: turn each of the 18 eccentrics to the firm finger pinch of page 4.2; write down how many needed more than a quarter turn; more than 3 of 18 means the wheels are creeping: replace them.",
        "Do not leave the carriage parked on one spot: after each day of play nudge it 25 mm (a third of a wheel turn, 75 mm circumference) so the same patch of each wheel is not under the flank load; park it at the home posts only for the night.",
        "Check the preload once a month with the unload weight test on the real carriage (arm stowed): unload moment 0.9 P - 1.85 N.m (34 N.m at 40 N)."], "24 h at the chosen preload, then re-measure; re-tension every 100 games.", fs=25)

def cost():
    pg, d = base("0.8", "Bag 0 · Read first", "What it costs (estimates)")
    tot = W.cost_rows(); rows = [["A. V-wheels on 2040 beams (this manual): parts without deck", f"about ${tot}", "beams 70, wheels and axles 67, brackets/T-nuts/plates 38, plate 20, servo + pulley + belt 51, mini chain, flat bar, stops, drag-rated cables, 12 V 3 A supply 72"],
                                  ["Deck: 18 x 2x4x10 ft + screws + shims", f"about ${W.DECK_COST}", "same for both options"],
                                  ["TOTAL option A", f"about ${tot+W.DECK_COST}", "was estimated at about $260 + $110 before this design (more wheels, wider beams, chain on top, longer cable)"],
                                  ["B. MGN15H rails + NEMA17 (appendix B)", "about $600 + $110", "4 rail kits 280, 4080 beam 70, drive and electronics 128, chain 24, plate and hardware 100"],
                                  ["Fallback if the bench test fails: A's beams + MGN15H rails", "about +$240", "rails in the top slots of the two beams (blocks 25 x 25 pattern at y = +-60), same plate re-drilled"]]
    y = table(d, 30, 240, ["Item", "Estimate", "Where it goes"], rows, [620, 230, 690], fs=26)+20
    for t in ("ALL prices are estimates from docs/SIMUL_RAIL.md 3g and typical US prices; Amazon prices could not be read; nothing is ordered.", "Not counted: tools you own, the arm's 12 V supply and bus board (the carriage servo shares them), 3 g of PLA.", "Bench test first: about $40 of the above (pages 0.7, 0.7b); if it fails, only that is lost."):
        y = para(d, "• "+t, 40, y, F(28, False), C.W-80)+8
    draft_bar(d); save(pg, "0_8", "What it costs (estimates)", f"A about ${tot} + ${W.DECK_COST} deck; B about $600 + $110.")


def plate_drawing():
    pg, d = base("3.1", "Bag 3 · Carriage plate", "Make the carriage plate")
    sc = 4.4; cx0, cy0 = 60+150*sc, 520
    def P(x, y): return (cx0+x*sc, cy0-y*sc)
    d.rectangle((P(-150, 70)[0], P(-150, 70)[1], P(150, -70)[0], P(150, -70)[1]), fill=(225, 228, 236), outline=C.DARK, width=5)
    for dx in C_WDX:
        for sg in (-1, 1): px, py = P(dx, sg*38); d.ellipse((px-7, py-7, px+7, py+7), fill="white", outline=C.RED, width=3)
    for lx, ly in ((119.2, 35.0), (119.2, -35.0), (17.2, 40.0), (17.2, -40.0)): px, py = P(lx, ly); d.ellipse((px-8, py-8, px+8, py+8), fill="white", outline=C.BLUE, width=4)
    px, py = P(-110, -5); d.ellipse((px-14, py-14, px+14, py+14), fill="white", outline=C.ORANGE, width=4)
    for dx in (-128, -92):
        for dy in (3, -13): px2, py2 = P(dx, dy); d.ellipse((px2-4, py2-4, px2+4, py2+4), fill="white", outline=C.ORANGE, width=3)
    px, py = P(48, 0); d.line((px-14, py, px+14, py), fill=C.DARK, width=3); d.line((px, py-14, px, py+14), fill=C.DARK, width=3); d.text((px+16, py-24), "pan axis (x = 48)", font=F(22), fill=C.DARK)
    d.text((P(0, -82)[0], P(0, -82)[1]), "300 x 140 x 6 mm, 6061: top view, +x to the right, +y up", font=F(26), fill=C.DARK, anchor="mm")
    d.text((60, 915), "red: 18 x 5.5 mm wheel bolts at y = +-38, x = -132, -106, -80, -54, -28, -2, 34, 60, 86 (pitch 26 = wheel 24 + 2)", font=F(23), fill=C.RED, anchor="lm")
    d.text((60, 945), "blue: 4 x M5 5.5 mm for the arm base (provisional #61: drill LAST), 17 mm from the nearest wheel hole", font=F(24), fill=C.BLUE, anchor="lm")
    d.text((60, 975), "orange: servo boss 10 mm at (-110, -5) and 4 x M3 for the cradle (placeholder: check the cradle)", font=F(24), fill=C.ORANGE, anchor="lm")
    y = 1010
    for t in ("Aluminium route (recommended): 6061 6 mm from a 12 x 12 in plate (300 mm fits with 5 mm to spare): saw to 300 x 140, deburr, print this view at 100 percent as the template, centre-punch, drill 3 mm pilots then 5.5 mm; sandwich with a plywood scrap to stop breakout. Wheel holes first, base lugs last.",
              "Plywood route (cheap test plate, bench test): 12 mm birch plywood, same holes. It is stiffer sideways than it looks only if the grain runs along x.", "The plate does not fit the X1C or MK3S+ bed (300 mm): no printed plate (hardware/simul_rail/stl/carriage_plate_wheel.stl is a REFERENCE for drilling).",
              "Wheel bolt holes stay 17 mm from the lug holes (checked in tools/build_rail_parts.py, parts_check.json)."):
        y = para(d, "• "+t, 40, y, F(25, False), C.W-80)+6
    draft_bar(d); save(pg, "3_1", "Make the carriage plate", "Cut, deburr, drill 18 + 4 + 5 holes.")


def servo_note():
    text_page("5_0", "5.0", "Bag 5 · Belt drive (STS3215)", "Printed servo mount and pulley hub", [
        "NEW parts, drawn in hardware/simul_rail/tools/build_rail_parts.py: servo_cradle (60 x 38 x 21 mm: pocket 45.8 x 25.2 x 16 for the STS3215 body, 4 zip-tie slots, 4 x M3 flange holes) and pulley_hub (disc 22 x 4 with 4 x M3 on a 16 mm circle, stub 8.0 x 22 with a 0.6 mm D-flat for the pulley's grub screw). Both fit the X1C and MK3S+ beds (parts_check.json: watertight).",
        "PLACEHOLDERS (not measured): the servo's output boss is NOT at the pocket centre on the real STS3215 (the shaft sits near one end of the 45.4 mm side) and the horn's hole pattern is a guess. The body size (45.4 x 24.8 mm) is from the repo's SO-101 STL. Measure the real servo and horn with calipers, edit the two numbers in build_rail_parts.py and re-run before printing.",
        "Print: PLA, 4 perimeters, 40 percent infill for the cradle; 100 percent infill for the hub, stub standing up (layer lines across the bending load): the stub carries about 1 N.m (belt 50 N at r 19 mm, 20 mm of lever): stress about 20 MPa. If it creeps or cracks, press an 8 mm steel rod into the hub instead.",
        "Torque and speed (docs/SIMUL_RAIL.md 3g): 60 teeth x 2 mm = 120 mm per turn, 0.029 mm per encoder count, 51 N continuous / 154 N peak at the belt, 90 mm/s no load (60 to 70 loaded): a 0.5 m hop takes 6 to 8 s.",
        "Structural check of the two printed parts (cradle screws, hub stub): not done. Ask the structural agent if you want one."], "Measure the servo and horn before you print the cradle and hub.", fs=26)


def belt_page():
    pg, d = base("5.4", "Bag 5 · Belt drive (STS3215)", "Belt route and wrap")
    sc = 14.0; cx, cy = 800, 770
    def P(x, y): return (cx+x*sc, cy-y*sc)
    rp, ri = 19.1, 8.0; Pc = (0.0, 0.0); B = (-32.0, 14.0); A = (32.0, 14.0)
    def tang(c1, r1, c2, r2):          # internal tangent point angles (c1 ccw..) via the standard formula
        dx, dy = c2[0]-c1[0], c2[1]-c1[1]; dd = math.hypot(dx, dy); phi = math.atan2(dy, dx); a = math.acos((r1+r2)/dd); return phi+a, phi-a
    # belt over B (cw), under P (ccw), over A (cw): left run at y = 22
    tB = tang(B, ri, Pc, rp)[1]            # on B, leaving toward P (lower side)
    aB = tB if tB > -math.pi else tB
    th_B = math.atan2(Pc[1]-B[1], Pc[0]-B[0])+math.acos((ri+rp)/math.hypot(B[0], B[1]-0))*0   # fallback
    dd = math.hypot(B[0]-Pc[0], B[1]-Pc[1]); phi = math.atan2(Pc[1]-B[1], Pc[0]-B[0]); al = math.acos((ri+rp)/dd)
    tB_ang = phi+al; tP_in = tB_ang+math.pi          # tangent points: on B at tB_ang, on P at tB_ang+pi
    dd2 = math.hypot(A[0]-Pc[0], A[1]-Pc[1]); phi2 = math.atan2(A[1]-Pc[1], A[0]-Pc[0]); al2 = math.acos((rp+ri)/dd2); tP_out = phi2-al2; tA_ang = tP_out+math.pi
    wrapP = (tP_out-tP_in) % (2*math.pi); teeth = math.degrees(wrapP)/6.0
    def arc(c, r, a0, a1, n=80): return [P(c[0]+r*math.cos(a0+(a1-a0)*i/n), c[1]+r*math.sin(a0+(a1-a0)*i/n)) for i in range(n+1)]
    for c, r, col in ((B, ri, (150, 155, 165)), (A, ri, (150, 155, 165)), (Pc, rp, (200, 205, 215))):
        x, y = P(*c); d.ellipse((x-r*sc, y-r*sc, x+r*sc, y+r*sc), fill=col, outline=C.DARK, width=4)
    pathpts = [P(-50, 22)] + arc(B, ri, math.pi/2, tB_ang) + arc(Pc, rp, tP_in, tP_out+ (2*math.pi if tP_out < tP_in else 0)) + arc(A, ri, tA_ang if tA_ang > 0 else tA_ang+2*math.pi, math.pi/2) + [P(50, 22)]
    d.line(pathpts, fill=(30, 70, 160), width=14, joint="curve")
    x0, y0 = P(*Pc)
    for k in range(60):
        ang = math.radians(6*k+3); deg = math.degrees(ang) % 360; lo = math.degrees(tP_in) % 360; hi = math.degrees(tP_out) % 360
        on = (lo <= deg <= hi) if lo <= hi else (deg >= lo or deg <= hi); col = C.ORANGE if on else C.DARK
        d.line((x0+(rp*sc-10)*math.cos(ang), y0-(rp*sc-10)*math.sin(ang), x0+(rp*sc+10)*math.cos(ang), y0-(rp*sc+10)*math.sin(ang)), fill=col, width=5)
    d.text((x0, y0+rp*sc+55), "drive pulley, 60 teeth", font=F(34), fill=C.DARK, anchor="mm"); d.text(P(-32, 14-ri-3), "idler B", font=F(32), fill=C.DARK, anchor="mm"); d.text(P(32, 14-ri-3), "idler A", font=F(32), fill=C.DARK, anchor="mm")
    para(d, f"Plan view, belt flat. The belt weaves over idler B, under the 60T pulley, over idler A (S-bend). Wrap on the pulley: {math.degrees(wrapP):.0f} degrees = {teeth:.0f} teeth (rule: at least 6).", 40, 225, F(26), C.W-80)
    para(d, "Idlers 32 mm either side of the pulley and 14 mm toward +y; belt line y = +17 mm in the corridor between the wheels (wheels at |y| from 26 mm).", 40, 300, F(24, False), C.W-80)
    y = 1180
    for t in ("Left clamp, idler B, pulley, idler A, right clamp (page 5.3). The belt is one piece, anchored at both beam ends: the servo pulls the carriage along it.", "Belt level z = 36 mm (clamps hang under the anchor bars); the plate underside is at 56, the beam tops at 40.", "Tension and cut LAST (page 5.5): leave 100 mm of tail at each clamp."):
        y = para(d, "• "+t, 40, y, F(27, False), C.W-80)+8
    draft_bar(d); save(pg, "5_4", "Belt route and wrap", f"Wrap {math.degrees(wrapP):.0f} degrees, {teeth:.0f} teeth on the 60T pulley.")
    return math.degrees(wrapP), teeth


def lane():
    pg, d = base("6.2a", "Bag 6 · Cables on top", "Cable route: igus chain R28 in the gap")
    sc = 3.0; x0 = 300; zb = 560                                    # side view along the beam: x -> px, z up
    X = lambda x: x0+x*sc; Z = lambda z: zb-z*sc
    d.rectangle((40, zb, C.W-40, zb+22), fill=(220, 190, 140))
    d.rectangle((X(0), Z(62), X(150), Z(56)), fill=(190, 195, 205), outline=C.DARK, width=3); d.text((X(75), Z(66)), "plate (to its front edge)", font=F(20), fill=C.DARK, anchor="mm")
    d.rectangle((X(10), Z(40), X(60), Z(32)), fill=(150, 160, 175), outline=C.DARK, width=2); d.text((X(35), Z(36)), "pulley z 32-40", font=F(16), fill=C.DARK, anchor="mm")
    d.rectangle((X(-100), Z(22), X(190), Z(0)), fill=C.ORANGE, outline=C.DARK, width=2); d.text((X(40), Z(11)), "ground run  z 0-22 (assumed)", font=F(18), fill="white", anchor="mm")
    d.rectangle((X(150), Z(78), X(190), Z(56)), fill=C.ORANGE, outline=C.DARK, width=2); d.arc((X(190)-28*sc*1.0, Z(67), X(190)+28*sc, Z(11)), -90, 90, fill=C.ORANGE, width=10)
    d.text((X(190)+30*sc+14, Z(40)), "bend R28 (centre line), ahead of the plate", font=F(20), fill=C.DARK, anchor="lm"); d.text((X(150), Z(86)), "moving run z 56-78, on the plate front edge", font=F(20), fill=C.DARK, anchor="lm")
    d.text((C.W//2, zb+50), "side view along the beam (not to scale in x). Chain y = -27.5 to -12.5, between the beams.", font=F(22), fill=C.DARK, anchor="mm")
    rows = [["under the plate, over the pulley and hub (y -24 to 14)", "32 mm (deck to pulley)", "22 high (assumed)", "10 mm"], ["under the plate, beside the wheel nuts (z 22 up, |y| 33.5 up)", "plan: chain edge y = -27.5", "15 wide (assumed)", "6 mm in plan, 0 vertical needed"], ["beside the bracket feet (3 mm high, end at |y| = 35)", "chain edge y = -27.5", "not over them", "7.5 mm in plan"], ["ahead of the plate: the stack, centre-line R28", "free above the gap", "78 tall (about 94 if R28 is the inner radius)", "belt 31 mm in plan; anchor bars 13 mm below"]]
    y = table(d, 30, zb+80, ["Place", "Available", "Chain (assumed)", "Margin"], rows, [560, 380, 320, 280], fs=22)+10
    for t in ("PART (manufacturer pages, text only): igus energy chain 09.10.028.0: inner height 15, inner width 10, R28, openable along the outer radius, max cable OD 13 mm, EUR 38 for 50 links (EUR 0.76 per link), https://www.igus.eu/product/series-09 . Alternative E2.15.10.028.0: inner height 14.4, inner width 10, R28, max OD 12.5 mm, EUR 0.50 per link, https://www.igus.eu/product/series-E2-15 . Not SparkFun ROB-13207 (R20, 22 mm outer width: too tight). In igus naming the inner height is the dimension in the bending plane: with the chain lying flat it is vertical.",
              "NOT CONFIRMED (not on the pages, only in the drawing / CAD at igus-cad.com): the outer height ha (assumed 22 = hi 15 + walls) and outer width Ba (assumed 15 = Bi 10 + walls), the link pitch (so the link count and price: 2.4 m is about 120 to 160 links: EUR 60 to 120), and whether R28 is the centre line or the inner radius. Budget: the chain must be 29 mm tall or less (3 mm under the pulley) and 60 mm wide or less: any igus 10 x 15 fits. Confirm before ordering.",
              "CYCLES: about 45 carriage moves per game, 1000 games in 40 days = about 4.5 x 10^4 moves plus homing and tests: design for 10^5 flex cycles. Drag-chain-rated cables (1 million cycles, dynamic radius at most 7.5 x OD): at R28 the OD must be 3.7 mm or less. Servo bus 3 x 0.14 to 0.25 mm2 and the 12 V pair 2 x 0.5 mm2 qualify; a USB 2.0 camera cable does not (typical 4.5 to 6 mm OD): find a 3.7 mm one or flex-test it (#400: 2,000 cycles with the camera streaming, then 10^5 on a bench).",
              "ARM SWEEP over the 78 to 94 mm tall loop ahead of the plate: not checked (the reach agent)."):
        y = para(d, "• "+t, 40, y, F(21, False), C.W-80)+5
    draft_bar(d); save(pg, "6_2a", "Cable route: igus chain R28 in the gap", "igus 09.10.028.0 (or E2.15.10.028.0): 10 mm margin under the plate; outer size to confirm.")

def wiring():
    pg, d = base("6.4", "Bag 6 · Hard stops and cables", "Wiring on the arm's servo bus")
    boxes = {"12 V supply (the arm's)": (60, 270, 400, 100), "bus board (USB, the arm's)": (60, 450, 400, 140), "PC (USB)": (60, 680, 400, 90), "splitter on the carriage": (640, 450, 380, 140), "arm servo 1": (1150, 300, 360, 100), "arm servos 2 to 6": (1150, 440, 360, 100), "carriage servo ID 7": (1150, 640, 360, 100), "12 V 3 A supply (rail servo only)": (640, 780, 520, 90)}
    for k, (x, y, w, h) in boxes.items(): d.rounded_rectangle((x, y, x+w, y+h), 16, fill=C.GREY, outline=C.DARK, width=4); d.text((x+w/2, y+h/2), k, font=F(26), fill=C.DARK, anchor="mm")
    d.line((260, 370, 260, 450), fill=C.RED, width=8); d.line((460, 520, 640, 520), fill=C.BLUE, width=8); d.line((1020, 480, 1150, 350), fill=C.BLUE, width=8); d.line((1330, 400, 1330, 440), fill=C.BLUE, width=8); d.line((1020, 560, 1150, 690), fill=(30, 100, 220), width=5); d.line((1160, 825, 1330, 825, 1330, 740), fill=C.RED, width=8); d.line((260, 680, 260, 590), fill=C.DARK, width=6)
    d.text((550, 495), "through the chain", font=F(22), fill=C.BLUE, anchor="mm"); d.text((1090, 640), "signal + GND only", font=F(22), fill=C.BLUE, anchor="mm"); d.text((1250, 280), "signal + VCC + GND", font=F(22), fill=C.BLUE, anchor="mm"); d.text((1250, 860), "12 V + GND, 18 AWG pair", font=F(22), fill=C.RED, anchor="lm")
    y = 930
    for t in ("The bus board stays at the deck end. Its bus cable (signal, VCC, GND) goes through the mini chain to the carriage and to a 3-way splitter there: one branch to the arm's servo 1 and the rest (as before, powered by the arm's supply), the other branch to the carriage servo (ID 7) as SIGNAL + GND ONLY (omit the VCC wire in this branch: a stock splitter passes V+ through, so remove that pin, page 6.5b).",
              "The carriage servo gets its own 12 V from a separate 12 V 3 A supply on an 18 AWG pair through the chain (page 6.5); its two connectors are in parallel inside the servo, so one cable carries the 12 V only and the other the bus signal and GND only: the two supplies are never joined except by the common ground.",
              "Servo ID 7 is set with the servo alone on the bus BEFORE it goes on the plate (page 7.1). The driver is src/robot/carriage_driver.py (CarriageConfig servo_id 7, mm_per_turn 120, direction +1 = toward +x; set stroke_mm = 2290 for this 2.62 m beam, page 7.2).",
              "Connector family of the STS3215 bus (3-pin, 1.0 or 2.0 mm pitch) is not checked here: take it from the servo. Add a zip-tie loop at every connector."):
        y = para(d, "• "+t, 40, y, F(26, False), C.W-80)+8
    draft_bar(d); save(pg, "6_4", "Wiring on the arm's servo bus", "Bus board, chain, servo 7, arm servo 1: proposed, not wired.")


def supply_page():
    import supply_budget as SB
    pg, d = base("6.5", "Bag 6 · Hard stops and cables", "12 V supply headroom (on paper)")
    rows = [["shoulder lift (38 to 45 % of 2.94 N.m)", f"{SB.amps(1.13):.2f} to {SB.amps(1.32):.2f}", "LONG_ARM_JOINT_MARGINS.md"], ["elbow (33 to 38 %)", f"{SB.amps(0.97):.2f} to {SB.amps(1.11):.2f}", "ELBOW_OPTIONS.md: 0.9 A at 0.97 N.m"], ["wrist flex, pan, roll, gripper holding", f"{SB.amps(0.45)+2*SB.amps(0.1)+SB.amps(0.33):.2f}", "ASSUMED loads 0.45 / 0.1 / 0.1 / 0.33 N.m"],
            ["ARM total, typical to far pose", f"{SB.typ:.2f} to {SB.mx:.2f}  ({SB.typ/5*100:.0f} to {SB.mx/5*100:.0f} % of 5 A)", "idle 0.05 A per servo ASSUMED"], ["rail servo moving (friction 7 N + 1 m/s2 on 3 kg)", f"{SB.rail_move:.2f}", "pulley r 19.1 mm"], ["rail servo homing (200/1000)", f"{SB.rail_home:.2f}", "arm stowed"], ["rail servo at its 600/1000 torque limit", f"{SB.rail_limit:.2f}", "fault protection 2.6 A"],
            ["TYPICAL: arm + rail moving", f"{SB.typ+SB.rail_move:.2f} to {SB.mx+SB.rail_move:.2f}  ({(SB.typ+SB.rail_move)/5*100:.0f} to {(SB.mx+SB.rail_move)/5*100:.0f} %)", "OK on a 12 V 5 A supply"], ["PEAK: arm far pose + rail at its limit", f"{SB.mx+SB.rail_limit:.2f}  ({(SB.mx+SB.rail_limit)/5*100:.0f} %)", "over the supply"], ["TRANSIENT: shoulder + elbow at the 80 % latch + rest", f"{SB.arm_peak:.2f}  ({SB.arm_peak/5*100:.0f} %, arm alone)", "over the supply already without the rail"]]
    y = table(d, 30, 230, ["Load", "Current (A)", "Basis"], rows, [640, 520, 380], fs=25)+14
    for t in ("RESULT: the arm's 12 V 5 A supply (docs/USER_CHECKLIST.md) carries the arm plus the moving rail servo at 67 to 73 percent in typical use: enough. It does NOT carry the peaks: the arm alone at a bad-command latch of shoulder and elbow draws about 5.5 A (docs/ELBOW_OPTIONS.md already says to cap Max_Torque_Limit), and a rail servo at its torque limit would add up to 1.7 A.",
              "DECISION: give the rail servo its OWN 12 V 3 A supply (about $10, page 0.3). It takes 0.2 to 1.7 A off the arm's supply (the arm stays at 63 to 69 percent), removes the voltage drop of the long bus cable (a 3.5 m, 22 AWG pair drops about 1.0 V at 2.7 A; the separate 18 AWG pair about 0.4 V), and a rail stall can no longer brown out the arm. A bigger single supply (12 V 8 to 10 A, about $20) would also work, but then the 3.5 m of cable still drops 0.4 V at the rail's stall.",
              "ASSUMED, not measured: idle current, the wrist, pan, roll and gripper loads, Kt = 2.94 N.m / 2.7 A. Check on the bench: a clamp meter or a bench supply with a display on the arm's supply while the arm holds the far pose and the rail moves (add to the in-person checklist #400).",
              "The servo's Protection_Current and Torque_Limit stay on (they are what keeps a rail stall at 2.6 A or less); the driver sets them at start-up."):
        y = para(d, "• "+t, 40, y, F(25, False), C.W-80)+6
    draft_bar(d); save(pg, "6_5", "12 V supply headroom (on paper)", "Arm + rail 67 to 73 percent of 5 A; rail servo on its own 12 V 3 A.")


def isolation_page():
    pg, d = base("6.5b", "Bag 6 · Hard stops and cables", "SAFETY: isolate servo 7's V+")
    def conn(x, y, label, v=True, cut=False):
        d.rounded_rectangle((x, y, x+150, y+70), 10, fill=(235, 235, 240), outline=C.DARK, width=4)
        for i, (nm, col) in enumerate((("S", (220, 180, 40)), ("V+", C.RED), ("G", C.DARK))):
            cx = x+25+i*50
            if nm == "V+" and cut: d.ellipse((cx-9, y+26, cx+9, y+44), fill="white", outline=C.RED, width=3); d.line((cx-9, y+26, cx+9, y+44), fill=C.RED, width=3); continue
            d.ellipse((cx-9, y+26, cx+9, y+44), fill=col, outline=C.DARK, width=2)
        d.text((x+75, y+95), label, font=F(24), fill=C.DARK, anchor="mm")
    conn(60, 300, "from the chain"); conn(500, 230, "A: arm servo 1 (3 pins)"); conn(500, 400, "B: servo 7 (V+ EMPTY)", cut=True)
    d.rounded_rectangle((300, 300, 380, 370), 10, fill=C.GREY, outline=C.DARK, width=4); d.text((340, 335), "split", font=F(22), fill=C.DARK, anchor="mm")
    d.line((210, 335, 300, 335), fill=C.BLUE, width=6); d.line((380, 320, 500, 265), fill=C.BLUE, width=6); d.line((380, 350, 500, 435), fill=C.BLUE, width=4)
    d.text((800, 280), "A stock splitter joins ALL THREE pins.", font=F(26), fill=C.RED, anchor="lm"); d.text((800, 320), "Left alone it would tie the arm's 12 V to servo 7's own 12 V", font=F(26), fill=C.RED, anchor="lm"); d.text((800, 360), "through the bus: two supplies in parallel.", font=F(26), fill=C.RED, anchor="lm")
    d.text((800, 430), "Branch B carries S and G only.", font=F(28), fill=(30, 120, 60), anchor="lm")
    y = 560
    for t in ("HOW (pick one). (a) Build branch B as its own cable: crimp a 3-pin housing with the signal and GND pins only and leave the V+ cavity EMPTY (no pin), a dab of hot glue in the empty cavity. (b) Take a ready cable: release the V+ pin latch with a needle or a pin extractor, pull the pin and wire out, heat-shrink the stub and fold it back, cavity left empty. (c) Power-injection board: a 3-pin bus board with a V+ solder jumper: cut the jumper between the two bus segments and feed servo 7's segment from the 12 V 3 A supply.",
              "Do NOT trust wire colours: identify S, V+ and GND on the servo's connector with the multimeter and the servo's datasheet; the pin order of the Feetech bus is not the same as the colours of some cables.",
              "Servo 7's SECOND connector (parallel to the first inside the servo) takes the 12 V + GND cable from its own supply and nothing else; never plug it into the arm's chain."):
        y = para(d, "• "+t, 40, y, F(25, False), C.W-80)+6
    rows = [["1", "BOTH supplies unplugged, everything else connected. Meter on continuity.", ""], ["2", "servo 7 bus-connector V+  to  arm V+ (servo 1's V+ pin, and the arm supply's + terminal)", "OPEN: no beep, over 100 kohm. A beep = V+ is joined: STOP, redo branch B"], ["3", "servo 7 bus-connector V+  to  its own 12 V 3 A supply's + (cable end)", "BEEP only through the separate 12 V cable, not via the bus"], ["4", "GND of the two supplies (servo 7 GND to arm GND)", "BEEP (the common ground is intended)"], ["5", "signal pin end to end: bus board S to servo 7 S", "BEEP"], ["6", "Only then plug the arm supply, ping IDs 1 to 6; then plug the 12 V 3 A and ping ID 7", "all answer; servo 7 alone off the arm supply: it must NOT answer"]]
    y = table(d, 30, y+10, ["#", "Check (before and while powering)", "Expected"], rows, [60, 800, 680], fs=22)+8
    draft_bar(d); save(pg, "6_5b", "SAFETY: isolate servo 7's V+", "Branch to servo 7 = signal + GND only; meter check before any power.")


def stop_page():
    pg, d = base("STOP", "Read before the first power-on", "Hazards", chip=C.RED)
    rows = [("PINCH", "18 preloaded wheels and a belt: the carriage can trap fingers between the plate and the beams. Power off to adjust."), ("ARM", "Never run the arm on the plate until the carriage has been homed and moved by software end to end with nothing on it."), ("12 V", "A stalled servo draws 2.7 A: the fault path is the torque limit and Protection_Current set by the driver. Never disable them."), ("LIFT-OFF", "The plate is held down only by wheel preload: at 40 N per wheel one flank unloads at 34 N.m of roll (the swing is 15, the stall 29): re-check the preload every 100 games. Stay clear of the plate edge when the arm moves.")]
    y = 250
    for ic, t in rows:
        h = 190; card(d, 40, y, C.W-80, h, fill=(253, 240, 240), outline=C.RED); d.rounded_rectangle((70, y+30, 280, y+h-30), 20, fill=C.RED); d.text((175, y+h/2), ic, font=F(40), fill="white", anchor="mm"); para(d, t, 310, y+40, F(30, False), C.W-400); y += h+20
    draft_bar(d); save(pg, "stop", "Hazards", "Prototype: everything here is untested.")


def power_pages():
    text_page("5_5", "5.5", "Bag 5 · Belt drive (STS3215)", "Tension the belt", [
        "Tension: with both clamps fixed, push the carriage by hand to mid-stroke and pluck the belt: it must ring, and a 5 mm push against the belt must need 10 to 20 N. Fine adjustment: move one clamp along the anchor bar's slot (M5 T-nut) and re-tighten.",
        "Do not over-tension: belt stiffness EA 25 kN (ASSUMED, no datasheet) over 2.6 m is about 10 N/mm: 2 mm of stretch is 20 N and eats the 0.5 mm the arm's grasp budget allows; the model calls for 24 to 50 N/mm (docs/SIMUL_RAIL.md 5) which a 4 m belt cannot give: measure it (page 7.3).",
        "Gearbox backlash (assumed 0.5 to 1 degree): 0.17 to 0.33 mm at the belt, inside the vision calibration.", "Cut the belt to length LAST, leaving 100 mm of tail at each clamp."], "Ring when plucked, 5 mm push needs 10 to 20 N.")
    text_page("7_1", "7.1", "Bag 7 · Power-on, homing, tests", "Servo ID and first move", [
        ("Servo alone on the bus",),
        "Before the servo goes on the plate: connect ONLY the new STS3215 to the bus board (arm unplugged), set its ID to 7 with the repo's ID tool (the arm uses 1 to 6); read Present_Position and move it by hand: the counts change by 4096 per turn.",
        "Check the 12 V supply: voltage at the servo connector with the servo idle, then during a short wheel-mode spin (a drop over 0.5 V: use the separate 18 AWG pair).",
        ("On the carriage, arm unplugged",),
        "Run the driver's dry-run with nothing on the plate: torque limit 600/1000, speed 80 mm/s, stall protection set at start-up. Command +20 mm: the carriage must move 20 mm toward +x (flip direction in the config otherwise). Never run the arm on the plate yet."], "ID 7, then 20 mm with nothing on the plate.")
    text_page("7_2", "7.2", "Bag 7 · Power-on, homing, tests", "Homing against the hard stop", [
        "Position is LOST at power-off: every start homes. The driver (src/robot/carriage_driver.py, CarriageConfig defaults) creeps toward the home stop at 15 mm/s with a gentle torque limit (200/1000 = 0.6 N.m = 31 N at the belt), declares the stop after 0.6 s without motion while pushing, restores the normal limit, backs off 10 mm and sets x = 0 there. It refuses unless the caller says the arm is stowed, and gives up after the stroke + 150 mm.",
        "Home end = the posts at x = 226 (page 6.1). Stroke between the two post pairs: plate centre from 382 to 2666 mm = 2284 mm. Set stroke_mm = 2290 (the default 2300 plus the 10 mm back-off would put the far soft limit past the far posts): soft limits [0, 2270].",
        "Stall detection while moving is LOG-ONLY (you prefer watching it fail to being killed); motor protection (Torque_Limit, Protection_Current, Max_Temperature_Limit) stays on.",
        "Checks: home 5 times; the x = 0 repeats within 0.3 mm (dial indicator on the plate edge); the plate must not creep off the posts after the back-off. Arm stowed (stock rest pose) every time."], "Stall at 31 N, back off 10 mm, x = 0.")
    text_page("7_3", "7.3", "Bag 7 · Power-on, homing, tests", "Slide-and-return and twist tests", [
        ("Test 1: slide and return",),
        "Dial indicator on a stand at the deck, tip on the plate edge. Home, zero the indicator. Move 1000 mm out and back 20 times; write the reading after each return. Target: all within 0.1 mm; accept 0.2 mm (the stops are calibrated per square).",
        ("Test 2: belt stretch",),
        "Push the plate 5 mm by hand against the belt (servo holding) with a spring scale: stiffness = force / 5 mm. Post the number on #229.",
        ("Test 3: twist of the whole carriage (the #229 test, full layout)",),
        "Stick 0.5 m across the plate, 2 kg on its end (9.8 N.m). Dial on the stick tip. Pass: under 0.5 mm of tip shift at 0.5 m with no lift-off at the chosen preload (40 N) (the model expects 0.5 mm at 9.8 N.m for k = 0.2). Compare with the bench rig (K = 4.5 times the rig K4).",
        "Record: date, belt tension, the 20 return readings, stiffness and twist numbers: post on #229 and #345."], "Return within 0.1 mm, twist under 0.5 mm.", fs=27)


def appendix_b():
    text_page("B_1", "B", "Appendix · Option B (MGN15H rails)", "Option B in short (kept, not the build)", [
        "What: two MGN15 rails in the top slots of ONE 4080 beam (S = 40 mm), four MGN15H blocks under a 300 x 110 plate, NEMA17 + 20T belt, SKR Mini E3 V3 board + Marlin, 24 V supply, two end switches. Stiffness 48,000 N.m/rad (docs/SIMUL_RAIL.md 3f), 0.16 mm per 15 N.m swing.",
        "Cost: about $600 without the deck ($710 with it), 2.5 days to build, rails parallel to 0.05 mm over 2.46 m is the hard part. It also needs a USB-serial wrapper for Marlin that does not exist in the repo.",
        "Why it is only an appendix: you chose the cheaper wheels (2026-12-04). It becomes the fallback (+$240 on top of option A's beams) if the wheel bench test fails.",
        "Its printed parts exist in hardware/simul_rail/stl (motor_mount, belt_clamp, idler_bracket, endstop_flag, carriage_plate_across/along). Its full 39-page manual is in the git history of this folder (commit 4ab50d50); pages 1.2 to 1.3 and the deck pages are shared with option A.",
        "Boards' near edge: B needs 75 mm beside its 80 mm beam for its 15 x 30 chain lane; A now needs the same 75 mm (plate 140 wide, brackets and the mini chain inside the gap), so neither option moves a board."], "Not the build: the fallback.", fs=27)
    pg, d = base("B2", "Appendix · Option B (MGN15H rails)", "Option B parts (from its manual)")
    rows = [[r[0], r[1]] for r in TB.BUY[:16]]
    y = table(d, 30, 230, ["Item", "Qty"], rows, [1300, 240], fs=24); draft_bar(d); save(pg, "B_2", "Option B parts (from its manual)", "Appendix: B's Buy list, first 16 rows.")


C_WDX = None
def run(steps):
    global C_WDX
    C_WDX = R.C["WHEEL_DX"]
    cover(); RP.depends(); stiffness(); RP.bom("0_3", "0.3", "Buy (est. USD)", [[r[0], r[1], r[2], r[4]] for r in W.BUY], ["Item", "Qty", "Spec", "Est $"], [640, 150, 640, 110], per_page=6)
    RP.bom("0_4", "0.4", "Make", [[a, b, c, e] for a, b, c, e in W.MAKE], ["Item", "Qty", "Spec", "How"], [560, 100, 600, 290], per_page=9)
    RP.tools(); RP.inserts(); bench(); bench2(); cost(); RP.lumber(); RP.lumber_cut(); plate_drawing(); servo_note(); wrap = belt_page(); lane(); wiring(); supply_page(); isolation_page(); stop_page(); power_pages(); appendix_b()
    if steps: RP.step_pages()
    ORDER = ["cover", "0_1", "0_2", "0_3a", "0_3b", "0_3c", "0_3d", "0_4", "0_5", "0_6", "0_7", "0_7b", "0_8", "1_1", "1_1b", "step_1_2", "step_1_3", "step_1_4", "step_1_5", "step_1_6", "step_2_1", "step_2_2", "step_2_3", "3_1", "step_3_2",
             "step_4_1", "step_4_2", "step_4_3", "5_0", "step_5_1", "step_5_2", "step_5_3", "5_4", "5_5", "step_6_1", "step_6_2", "6_2a", "step_6_3", "6_4", "6_5", "6_5b", "7_1", "7_2", "7_3", "stop", "B_1", "B_2"]
    have = {p["id"]: p for p in pages}
    if steps:
        missing = [i for i in ORDER if i not in have]; extra = [i for i in have if i not in ORDER]; assert not missing and not extra, (missing, extra)
        pages[:] = [have[i] for i in ORDER]
    json.dump(pages, open(RP.OUT/"pages.json", "w"), indent=1); print(len(pages), "pages;", "wrap", wrap)


if __name__ == "__main__":
    run("--steps" in sys.argv)
