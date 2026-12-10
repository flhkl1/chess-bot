"""The 10 ft table frame: positions, cut list, nail count, saddle screw check, brace clearance. Run: python3 table_layout.py
Everything in inches unless a name ends in _mm. x is along the table from the top's end (= the frame's end: the frame is FLUSH with the 120 in top);
y across from the rail line (y = 0); z up from the floor. Written for guide sections 1, 2 and 4 and sheet A (agent "table", 2026-12-08).
The top's length (120 in) is the one parameter that moves everything: change TOP_IN and re-run; nothing else is typed by hand except the
member sizes. ASSUMPTIONS are marked. Nothing here is built or tested."""
import math, itertools
from shapely.geometry import Polygon, box
from shapely import affinity
IN = 25.4
TOP_IN = 120.0                        # 10 ft top = 3048 mm (S7 7.1); the frame is the same length (flush), see the guide's section 2
WIDTH_IN = 47.75                      # frame width (S7 7.1); the 48 in OSB overhangs 1/8 in each side
T, H = 1.5, 3.5                       # a 2x4: 1.5 x 3.5 in
JOIST_LEN = WIDTH_IN - 2*T            # 44.75
RAIL_BOARD = 92.25                    # the store's 2x4x92-1/4 (#00418)
EXT = TOP_IN - RAIL_BOARD             # 27.75: the extension piece that makes the rail 120 in
SISTER = 21.0                         # sister board across the rail joint (10-1/2 in each side)
SEAM = 12.0                           # OSB end strips 12 in; seams at 12 and 108 in
LEG, BRACE, KERF = 29.5, 15.0, 0.125
Z_RAIL_TOP = 29.5; Z_RAIL_BOT = Z_RAIL_TOP - H
# ------------------------------------------------------------------ joists (centres)
SEAMS = [SEAM, TOP_IN - SEAM]
JOISTS_IN = [SEAMS[0] + 16*k for k in range(7)]                      # 12, 28, ..., 108 (the 7 interior joists; pitch 16 in)
assert abs(JOISTS_IN[-1] - SEAMS[1]) < 1e-9
END_J = [T/2, TOP_IN - T/2]                                        # end joists, centres
ALL_J = sorted(END_J + JOISTS_IN)
JOINT = RAIL_BOARD                                                 # rail A's butt joint at 92-1/4 from its factory end; rail B is turned end for end, so its joint is at 120 - 92-1/4 = 27-3/4
JOINT_J = 92.25; JOINT_B = TOP_IN - RAIL_BOARD                     # the joists at 92 and 28 are moved 1/4 in to centre on the two joints (staggered splices)
J_MOVED = {92.0: JOINT_J, 28.0: JOINT_B}
JC = [J_MOVED.get(c, c) for c in ALL_J]
def faces(c): return (c - T/2, c + T/2)
# ------------------------------------------------------------------ stringer blocks (between joist faces), per tube line
BLOCKS = []
for a, b in zip(JC[:-1], JC[1:]):
    BLOCKS.append((faces(a)[1], faces(b)[0]))                      # clear gap between joist faces: the block fills it (cut to the gap, a 1/4 in short is fine)
# ------------------------------------------------------------------ saddles (mm)
SADDLE_L, SCREW_DX = 40.0, 12.5                                     # option_d_parts.py saddle(): 40 long, screws at +-12.5
SADDLE_X = [124.0 + 400.0*k for k in range(8)]                      # symmetric about 1524 (= 3048/2)
SEAMS_MM = [s*IN for s in SEAMS]
def check_saddles(verbose=False):
    rows = []; ok = True
    for s in SADDLE_X:
        scr = [s - SCREW_DX, s + SCREW_DX]
        seam_gap = min(abs(s - sm) for sm in SEAMS_MM) - SADDLE_L/2     # clear distance from the saddle foot to a seam
        # which wood is under each screw, and how far to the nearest end-grain joint
        info = []
        for x in scr:
            for (a, b), name in zip(BLOCKS, [f"block{i}" for i in range(len(BLOCKS))]):
                if a*IN <= x <= b*IN:
                    info.append((name, round(min(x - a*IN, b*IN - x), 1)))
            for c in JC:
                lo, hi = faces(c)
                if lo*IN <= x <= hi*IN: info.append((f"joist@{c}", round(min(x - lo*IN, hi*IN - x), 1)))
        enough = len(info) == 2 and all(d >= 25 for _, d in info)    # at least 25 mm from any end-grain joint
        ok &= enough and seam_gap >= 25
        rows.append((s, round(seam_gap, 1), info))
    return ok, rows
# ------------------------------------------------------------------ cut list (bin pack on 92-1/4 in boards, kerf 1/8)
BLOCK_STD = 14.25                                                    # interior blocks: the gaps are 14.5, except 14.75 and 14.25 beside the moved joist; all cut 14-1/4
INTERIOR_GAPS = [round(b - a, 4) for a, b in BLOCKS[1:-1]]                # cut each block to its gap (14-1/4, 14-3/4, 14-1/2, 14-1/2, 14-3/4, 14-1/4)
END_BLOCK = round(faces(JC[1])[0] - faces(JC[0])[1], 4)             # 9.75
def piece_list():
    p = [("extension", EXT)]*2 + [("sister", SISTER)]*2 + [("joist", JOIST_LEN)]*9
    p += [("block", g) for g in INTERIOR_GAPS]*2 + [("end block", END_BLOCK)]*4
    p += [("leg", LEG)]*6 + [("brace", BRACE)]*10
    return p
def pack(pcs, cap=RAIL_BOARD):
    boards = []
    for name, L in sorted(pcs, key=lambda t: -t[1]):
        for b in boards:
            used = sum(l for _, l in b) + KERF*(len(b))             # a kerf after every piece already on the board
            if used + L <= cap + 1e-9: b.append((name, L)); break
        else: boards.append([(name, L)])
    return boards
def cuts(boards): return sum(len(b) for b in boards)
# ------------------------------------------------------------------ nails (10d) per the schedule in guide section 2
def nails():
    n = {}
    n["joist ends to rails (9 joists x 2 ends x 3, +1 at each of the 2 joint ends: 4 nails, 2 from each rail piece)"] = 9*2*3 + 2
    n["stringer blocks, 2 toe nails per end (16 x 2 x 2)"] = 16*2*2
    n["legs: 4 through the rail + 2 through the joist (6 legs)"] = 6*(4+2)
    n["knee braces: 4 nails each into the rail or joist, 10 braces (the 2 toe fasteners at the leg end are screws now: counted in SCREWS_25)"] = 10*4
    n["rail splices: 6 per side, 2 sides, 2 rails"] = 6*2*2
    perim = 2*(TOP_IN + 48); seams = 2*2*48
    n["OSB edges, 6 in o.c. (outer edge)"] = math.ceil(perim/6)
    n["OSB seams, both edges, 6 in o.c."] = math.ceil(seams/6)
    n["OSB field nails on the 5 interior joists, 12 in o.c. (4 each)"] = 5*4
    return n
# ------------------------------------------------------------------ knee brace clearance in the x-z plane against a rail's inner face
def brace_fit(side="left", margin=0.5, min_area=6.0):  # both ends: the neighbouring joists are at 27-3/4 and 92-1/4 (moved), bays 10-3/4 in
    """Corner leg against the seam joist. The along brace lies FLAT ON THE RAIL'S INNER FACE, beside the leg, its lower corner against the leg's edge. The neighbouring joist's end
    butts the same face (z 26 to 29.5), so the part of the brace above z = 26 must stop `margin` short of it. side='right' mirrors the leg to the 108 in joist, whose neighbour is the MOVED joist at 92-1/4."""
    if side == "left":
        leg_edge = faces(JC[1])[1] + H; jx0 = faces(JC[2])[0]; gap = jx0 - leg_edge
    else:
        leg_edge = faces(JC[-2])[0] - H; jx1 = faces(JC[-3])[1]; gap = leg_edge - jx1       # the leg's low-x edge, the next joist's high-x face
    best = None
    for th in range(35, 81):
        for zl10 in range(100, 260):
            zl = zl10/10
            rect = affinity.rotate(box(0, 0, BRACE, H), th if side == "left" else 180 - th, origin=(0, 0))
            rect = affinity.translate(rect, (leg_edge - rect.bounds[0]) if side == "left" else (leg_edge - rect.bounds[2]), zl - rect.bounds[1])
            x0, z0, x1, z1 = rect.bounds
            if z1 > Z_RAIL_TOP - 0.25: continue
            jn = box(jx0 - margin, Z_RAIL_BOT, jx0 + T, Z_RAIL_TOP) if side == "left" else box(jx1 - T, Z_RAIL_BOT, jx1 + margin, Z_RAIL_TOP)
            if rect.intersection(jn).area > 1e-6: continue
            area = rect.intersection(box(-50, Z_RAIL_BOT, 400, Z_RAIL_TOP)).area
            if area < min_area: continue
            clear = (jx0 - x1) if side == "left" else (x0 - jx1)
            cand = (th, round(zl, 1), round(x1 if side == "left" else x0, 2), round(z1, 2), round(area, 1), round(clear, 2))
            if best is None or th < best[0] or (th == best[0] and area > best[4]): best = cand
    return round(leg_edge, 3), round(gap, 3), best

# ------------------------------------------------------------------ MITRED brace ends (audit 1, M3): the lower end is cut so its face lies FLAT on the leg
def brace_mitre(side="left", th=55, L=BRACE, margin=0.5, z_top_gap=0.25):
    """Along brace, mitred lower end. The board (L x 3.5 in) leans th degrees from the rail (the x axis); its lower end is cut so that the end face is VERTICAL and lies flat
    on the leg's edge (1.5 in wide x H/cos(th) long): the lowest corner stays and the triangle on the leg side is sawn off. Returns (cut offset along the long edge, i.e. what
    the user marks with the square, lowest z, far x, far z, clear of the next joist), or None if it does not fit. Mirror for side='right'."""
    leg_edge = faces(JC[1])[1] + H if side == "left" else faces(JC[-2])[0] - H
    jx0 = faces(JC[2])[0] if side == "left" else faces(JC[-3])[1]
    rect = affinity.rotate(box(0, 0, L, H), th if side == "left" else 180 - th, origin=(0, 0))
    keep = box(0, -50, 100, 100) if side == "left" else box(-100, -50, 0, 100)
    r = rect.intersection(keep) if side == "left" else rect.intersection(box(-100, -50, rect.bounds[2], 100))
    if side == "right":                                           # mirror image: the vertical cut is through the lowest corner, kept side is x <= that corner
        lowest = min(rect.exterior.coords, key=lambda c: c[1]); r = rect.intersection(box(-100, -50, lowest[0], 100))
    best = None
    for zl10 in range(100, 260):
        zl = zl10/10
        rr = affinity.translate(r, (leg_edge - r.bounds[0]) if side == "left" else (leg_edge - r.bounds[2]), zl - r.bounds[1])
        x0, z0, x1, z1 = rr.bounds
        if z1 > Z_RAIL_TOP - z_top_gap: continue
        clear = (jx0 - x1) if side == "left" else (x0 - jx0)
        if clear < margin: continue
        if best is None or zl > best[0]: best = (zl, round(x1 if side == "left" else x0, 2), round(z1, 2), round(clear, 2), round(rr.area, 1))
    off = round(H*math.tan(math.radians(th)), 2)
    return None if best is None else dict(cut_offset_in=off, short_edge_in=round(L - off, 2), lowest_z=best[0], far_x=best[1], far_z=best[2], clear_in=best[3], contact_len_in=round(H/math.cos(math.radians(th)), 2))
# ------------------------------------------------------------------ checks added after audit 1 (the tests that would have caught B1, M1, M2)
PLANK_MM = (525.0, 152.4)                                          # plank 525 x 152.4 (geometry rev 8, 6 in rip; layout_10ft_D.json plank x0 -227 .. x1 298; section 5 step 1)
PANEL_IN = (24.0, 24.0)                                             # the 2 x 2 ft plywood panel as sold (nominal)
def plank_cut_ok(layout=None):
    """B1: the plank length must equal x1 - x0 from the layout file, and fit the panel with a 1/8 in kerf. Returns (length_mm, fits, rest_in)."""
    L = PLANK_MM[0]
    if layout:
        pl = layout.get("platform", {}).get("plank") or layout.get("plank")
        if pl and "x0" in pl and "x1" in pl: L = pl["x1"] - pl["x0"]
    l_in, w_in = L/IN, PLANK_MM[1]/IN
    return round(L, 1), (l_in + KERF <= PANEL_IN[0] and w_in + KERF <= PANEL_IN[1]), (round(PANEL_IN[0] - l_in - KERF, 2), round(PANEL_IN[1] - w_in - KERF, 2))
# screw bite per printed part (M2, M12): plastic + sheet above the wood, from the part files' generator numbers
SCREW_BITE_MIN = 25.0                                               # mm of thread in wood we require (about 1 in)
def screw_bite(screw_mm, plastic_mm, sheet_mm=11.1):
    return round(screw_mm - plastic_mm - sheet_mm, 1)
SADDLE_PLASTIC = 14.1                                               # option_d_parts.saddle(): head counterbore floor 14.1 mm above the table top (audit 1 M2)
STOP_PLASTIC = 14.0                                                 # end_stop (carriage rev 5): head-pocket floor 14 mm above the table
BITES = {"saddle #8 x 1-1/2": screw_bite(38.1, SADDLE_PLASTIC), "saddle #8 x 2-1/2": screw_bite(63.5, SADDLE_PLASTIC),
         "end stop #8 x 2-1/2": screw_bite(63.5, STOP_PLASTIC)}
# nail path (M1, minor 1): every nail must END inside its target member. Nails are 3 in (10d); entries are (name, thickness crossed before the target, target thickness).
NAIL_IN = 3.0
NAIL_PATHS = {
    "joist end, 3 nails through the rail": (T, 3.5),                              # through the 1-1/2 rail into the joist's end grain: 1-1/2 in of nail in the joist
    "joist end at a splice, nails through rail+sister (OLD order)": (T + T, 3.5),   # 3 in used up before the joist: bite 0
    "joist end at a splice, nails through the rail before the sister goes on (NEW)": (T, 3.5),
    "sister to rail": (T, T),                                      # 1-1/2 sister + 1-1/2 rail = 3.0: tip exactly at the far face
    "leg to rail": (T, T),
}
def nail_bite(path):
    before, target = path; left = NAIL_IN - before
    return dict(bite_in=round(min(left, target), 2), tip_at_or_past_far_face=left >= target - 1e-9)

# ------------------------------------------------------------------ store arithmetic (S7 7.2 as printed)
S7_LINES = [("epoxy", 1, 5.98), ("spade bit", 1, 7.97), ("M5x30 screw 2pc", 4, 1.95), ("M5 washer 4pc", 2, 2.97), ("10d nails 1 lb", 3, 7.37), ("#8x1-1/2 bugle 50pk", 1, 6.87),
            ("5/16 nylock 15pk", 2, 4.57), ("5/16x1 hex bolt 50pk", 1, 11.98), ("2x4x92-1/4", 14, 3.65), ("OSB 7/16", 2, 13.63), ("plywood 2x2", 1, 15.98), ("EMT 10ft", 2, 14.84)]
def store(lines=S7_LINES):
    sub = round(sum(q*p for _, q, p in lines), 2); tax = round(sub*0.105, 2); return sub, tax, round(sub + tax, 2)
# ------------------------------------------------------------------ the store list after audit 1 (guide section 1) and the whole-build total (M9)
HD_LINES = [("epoxy", 1, 5.98), ("spade bit", 1, 7.97), ("M5x30 screw 2pc", 4, 1.95), ("M5 washer 4pc", 3, 2.97), ("10d nails 1 lb", 6, 7.37),
            ("5/16 nylock 15pk", 2, 4.57), ("5/16x1 hex bolt 50pk", 1, 11.98), ("2x4x92-1/4", 14, 3.65), ("OSB 7/16", 2, 13.63), ("plywood 2x2", 1, 15.98), ("EMT 10ft", 2, 14.84), ("Titebond 5063 8 oz", 1, 3.98),
            ("M5x25 screw 2pc (idlers; price assumed = x30)", 1, 1.95), ("M5x16 10pk (snippet price)", 1, 5.99), ("M4x12 pack (ESTIMATE)", 1, 3.00), ("#8x2-1/2 screws 100pk (ESTIMATE)", 1, 9.98),
            ("mast tube 1 in x 3 ft (snippet price)", 1, 27.27), ("HDX 24 in bungee (read, S7)", 1, 3.28)]
# the #8 x 1-1/2 50 pk (32 saddle screws) is GONE: every #8 screw is now 2-1/2 in (64: 32 saddles, 8 stops, 4 anchors, 20 brace toe screws): NOT PRICED, so not in HD_LINES
SCREWS_25 = 32 + 8 + 4 + 20
M3_SHIP = [("M3x8 25pk", 1, 8.30), ("M3x10 20pk", 1, 5.98), ("M3 lock nut 4pc", 1, 1.95)]       # Home Depot ship-to-store (taxed)
ONLINE = [("bearings 2 x 20", 17.98), ("servo", 22.00), ("belt", 31.99)]
ONLINE_EST = [("powered USB hub (ESTIMATE)", 20.00), ("ChArUco print supplies (ESTIMATE)", 15.00)]   # no read price; in the total, flagged
HANDSAW = ("wood handsaw for the brace mitres (ESTIMATE)", 12.00)                                          # a tool, taxed at the store                                     # before shipping
import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__)))
import power_parts as PP                    # ONE source for the power parts (also read by hardware/simul_rail/tools/power_check.py); change prices THERE, nowhere else
POWER = PP.POWER
LEVEL = ("Stanley 48 in level (the flatness check, step 6, is REQUIRED: borrow one or buy)", 14.97)
TRUCK = 19.00
def whole_build():
    hd, hdtax, hdtot = store(HD_LINES)
    m3, m3tax, m3tot = store(M3_SHIP); lv, lvtax, lvtot = store([(LEVEL[0], 1, LEVEL[1]), (HANDSAW[0], 1, HANDSAW[1])])
    online = round(sum(p for _, p in ONLINE) + sum(p for _, p in ONLINE_EST), 2); power = PP.total()
    materials = round(hdtot + m3tot + online + power + TRUCK, 2)                       # materials and the truck, no tools
    total = round(materials + lvtot, 2)                                                 # plus the PRICED tool (the level); the other tools have no read price
    return dict(home_depot=(hd, hdtax, hdtot), m3_ship=(m3, m3tax, m3tot), level=(lv, lvtax, lvtot), online=online, power=power, truck=TRUCK, materials=materials, total=total,
                pi5=dict(delta=PP.PI5_DELTA, materials=round(materials + PP.PI5_DELTA, 2), total=round(total + PP.PI5_DELTA, 2)), optional=dict(board15=store([("2x4", 1, 3.65)])[2], tube3=store([("EMT", 1, 14.84)])[2]))

def guide_matches(path="docs/SIMUL_BUILD_GUIDE.md"):
    """The guide's power and whole-build numbers must equal power_parts / whole_build() (they were typed by hand and drifted twice).  Returns a list of mismatches."""
    g = open(path).read(); w = whole_build(); bad = []
    for label, val in (("power total", PP.total()), ("power total, low XT60", PP.total(True)), ("power without fuses", PP.without_fuses()), ("materials only", w["materials"]), ("materials plus tools", w["total"])):
        if "$%.2f" % val not in g: bad.append("%s $%.2f not in the guide" % (label, val))
    for label, val in (("Pi 5 power total", PP.total_pi5()), ("Pi 5 materials only", w["pi5"]["materials"]), ("Pi 5 materials plus tools", w["pi5"]["total"]), ("Pi 5 delta", PP.PI5_DELTA)):
        if "$%.2f" % val not in g and "+$%.2f" % val not in g: bad.append("%s $%.2f not in the guide" % (label, val))
    for stale in ("$476.50 materials", "$493.04 with", "$486.00", "$502.54", "$244.24", "$221.03", "stroke_mm` 2616", "x = 567", "313 mm", "525 x 150 (x", "within 250 mm", "26 x 30 x 44", "231 mm of the camera", "$140.50", "$510.18", "$493.64", "$139 to $141", "$123.16", "$124.51", "$17.21"):
        if stale in g: bad.append("stale number %s still in the guide" % stale)
    return bad

def yaml_matches(path="docs/simul_table_parts.yaml"):
    """The parts yaml must agree with this script (audit 1 minor 9: the yaml went stale twice). Returns a list of mismatches."""
    import yaml
    y = yaml.safe_load(open(path)); bad = []
    hd = {h["id"]: h for h in y["homedepot"]}
    if y["item_count"]["nails_needed"] != sum(nails().values()): bad.append("nails")
    if hd["H07"]["qty"] != SCREWS_25: bad.append("screws")
    if y["item_count"]["screws_8x2_5"] != SCREWS_25: bad.append("screws count")
    if hd["H02"]["qty"] != 14: bad.append("boards")
    if sum(p["qty"] for p in y["print"] if p["file"].endswith("end_stop.stl")) != 4: bad.append("stops")
    if sum(p["qty"] for p in y["print"] if p["file"].endswith("tube_saddle.stl")) != 16: bad.append("saddles")
    return bad
if __name__ == "__main__":
    print("rail extension", EXT, "in; joint on joist centre", JOINT_J)
    print("joist centres (in):", JC, "\n (mm):", [round(c*IN, 1) for c in JC])
    print("block gaps (in):", block_lengths := [round(b - a, 3) for a, b in BLOCKS])
    ok, rows = check_saddles()
    for r in rows: print(r)
    print("all 16 saddles ok (25 mm from every seam and joint):", ok)
    pcs = piece_list(); bs = pack(pcs)
    print("pieces", len(pcs), "boards needed beyond the 2 rails:", len(bs), "cuts:", cuts(bs)); 
    for i, b in enumerate(bs, 3): print(" board", i, [f"{n} {l}" for n, l in b], "used", round(sum(l for _, l in b) + KERF*len(b), 3), "left", round(RAIL_BOARD - sum(l for _, l in b) - KERF*len(b), 3))
    n = nails(); tot = sum(n.values())
    for k, v in n.items(): print(f"  {v:4d}  {k}")
    print("nails", tot, "+10 % spare ->", math.ceil(tot*1.1), "boxes at 57:", math.ceil(tot*1.1/57), "at 69:", math.ceil(tot*1.1/69))
    print("brace fit left :", brace_fit("left")); print("brace fit right:", brace_fit("right"))   # (leg edge, bay gap, (angle, z lower, far x, z max, in-rail area, clear of the joist))
    print("S7 7.2 total (sub, tax, total):", store())
    print("store list now (sub, tax, total):", store(HD_LINES), "; #8 x 2-1/2 screws:", SCREWS_25); print("whole build:", whole_build())
    for sd in ("left", "right"):
        print(f"mitred along brace, 55 deg, {sd}:", brace_mitre(sd, 55)); print(f"mitred across brace, 45 deg, {sd} (vertical leg face; no joist beside it, so margin ignored):", brace_mitre(sd, 45, margin=-999))
    print("plank cut (mm, fits the 2x2 ft panel, rest in):", plank_cut_ok())
    try: print("guide mismatches:", guide_matches())
    except FileNotFoundError: print("guide: run from the repo root")
    try: print("yaml mismatches:", yaml_matches())
    except FileNotFoundError: print("yaml: run from the repo root to check docs/simul_table_parts.yaml")
    print("screw bite (mm, need >= %.0f):" % SCREW_BITE_MIN, BITES)
    for k, v in NAIL_PATHS.items(): print("  nail", k, "->", nail_bite(v))
