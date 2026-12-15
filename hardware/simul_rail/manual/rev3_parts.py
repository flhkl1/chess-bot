"""Printed parts that carriage rev 3/4/5 of the 10 ft simul table adds or changes (guide sections 5 and 6, PR #591). DRAFT, ESTIMATES, nothing printed or fitted.
Same libraries and style as option_d_parts.py (trimesh + shapely + manifold3d).  python3 rev3_parts.py <outdir>  -> STLs + parts_check_rev3.json
Parts (LOCAL frame, install placement and print orientation in each docstring and in PLACE):
  belt_anchor_bar.stl (x2)  base screwed to the END JOIST, fixed half of a two-piece GT2 6 mm belt clamp at y = 0     belt_anchor_cap.stl (x2)  the other half (3 x M3 x 10)
  mast_foot.stl   T foot of the camera mast on the plank (4 x M5 x 16 into owned M5x10 inserts), epoxy socket for the 1 in square post
  mast_head.stl   camera head at the post top: cross arm + two camera bars (y = +-75), epoxy collar
  pi_box.stl, pi_box_lid.stl   vented electronics box strapped to the post's rear face
  idler_spacer.stl (x2)   ONE 14.2 mm sleeve per idler (rev 5g) that locates a 20T GT2 smooth idler on ONE M5 x 25 bolt into a plank-underside insert (rev 5: a fork does not fit, see the docstring)
  servo_cradle.stl   STS3215 cradle on top of the plank, 3 x M4 into owned M4x10 inserts (PLACEHOLDER pocket, #400)
All dimensions mm.  Platform frame: x along the rail, origin = pan axis - 48, z = 0 at the plank top (62 above the table), arm faces +x, pan axis x = +48, plank x -227..298 (525 x 152.4), rear truck centre -72.2, front truck 236.0.
Checks: each part against the beds (X1C 256 x 256, MK3S+ 250 x 210) in its print orientation, watertight, edge distance of every plank insert to the plank edges and tower slots (rule 16 mm)."""
import sys, json, math, pathlib
import numpy as np, trimesh
from shapely.geometry import Polygon, Point, box as sbox
from shapely.ops import unary_union
BEDS = {"X1C": (256, 256), "MK3S+": (250, 210)}
RT = trimesh.transformations.rotation_matrix
def ext(poly, h, z0=0.0):
    m = trimesh.creation.extrude_polygon(poly, h); m.apply_translation([0, 0, z0]); return m
def bx(x0, x1, y0, y1, z0, z1):
    m = trimesh.creation.box([x1-x0, y1-y0, z1-z0]); m.apply_translation([(x0+x1)/2, (y0+y1)/2, (z0+z1)/2]); return m
def cyl(r, z0, z1, x=0.0, y=0.0, n=32):
    """vertical cylinder from z0 to z1 at (x, y)"""
    m = trimesh.creation.cylinder(radius=r, height=z1-z0, sections=n); m.apply_translation([x, y, (z0+z1)/2]); return m
def cyl_y(r, y0, y1, x, z, n=24):
    """cylinder along y from y0 to y1 at (x, z)"""
    m = trimesh.creation.cylinder(radius=r, height=y1-y0, sections=n); m.apply_transform(RT(math.pi/2, [1, 0, 0])); m.apply_translation([x, (y0+y1)/2, z]); return m
def cut(m, *cs):
    for c in cs: m = m.difference(c, engine="manifold")
    return m
def uni(*ms): return trimesh.boolean.union(list(ms), engine="manifold")

PAN = 48.0; POST_X = -190.0; POST = 25.4; POST_FIT = 25.8           # post 1 in square steel tube, socket clearance 0.2 per side
PLANK = (-227.0, 298.0); PLANK_HALF_Y = 76.2
SLOTS = [(-105.2, -39.2), (203.0, 269.0)]                           # rev 5 tower slots (x ranges); y bands +y 22..60, -y -63..-19
SLOT_Y = [(22.0, 60.0), (-60.0, -22.0)]                             # rev 5f: the -y slot is 38 wide like the +y one (was -63..-19, 44 wide; the old width ate the support truck's bolt slots, audit 2 B3)
EDGE_MIN = 16.0
EDGE_MIN_M4 = 8.0                                                   # the 3 cradle inserts (M4 x 10, servo reactions under 60 N each): 8 mm to the servo bore edge

# ------------------------------------------------------------------ 1. belt anchor, local frame: x from the table end, y = rail line, z up from the table top
def belt_anchor_bar():
    """Local frame: x 0 = table end (the part spans x 2..28), y 0 = rail line, z 0 = table top.  Rev 5f (audit 2, B2/M5/M6): TOP z 41 (was 44), so it clears the plank underside (43.7 nominal; 43.5 for 18.5 mm ply, the worst case I design to) by 2.5 mm at both stops.
    Base 26 x 30 x 8 between the two end stops (the stops start at |y| = 16: 1 mm gap), 2 x #8 counterbored (4.5, head recess r 4.2 x 4 deep) at (x, y) = (8, +9) and (20, +9) down into the END JOINT (2x4 on edge, x 0..38.1: any y in +-540 is wood); both on the +y side, clear of the tower (y -8..0) and driven from above BEFORE the cap goes on (the cap, y 0..7, sits at z >= 18 over the heads' edge); recess walls 1.8 mm to the base edge (y 15) and to its end (x 2).
    Fixed half of the belt clamp: tower x 5..25, y -8..0, z 8..41 on 45 degree gussets (x 2..28 at z 8 down to 5..25 at z 16: the root is 26 wide, not 20), belt pocket on its y = 0 face z 31.0..39.5 and 0.9 deep with 9 ribs 1 x 0.5 at a 2 mm pitch (GT2 tooth grip);
    3 x M3 pilot 2.5, blind 6 deep (2.0 skin) from the y = 0 face at (x, z) = (9, 29), (21, 29), (15, 23).  All three are BELOW the belt: nothing fits above it under the 41 top.  Screws M3 x 10 (5.5 mm of thread in the tower).
    The belt (z 32..38 nominal, teeth toward the pocket) runs along +x at y = 0 and its z follows the plywood thickness (34.8 to 35.8 for 18.5 to 17.5 mm), inside the 8.5 mm pocket.  Belt pull is INWARD at about z 35: 152 N (stall) to 200 N (bump); it tips the post about the inner base edge (x = 28): screw withdrawal 229 N at x = 8 and 92 N at x = 20 for 152 N (301 and 122 N for 200 N), shear 137 N worst (76 direct + 114 from the 9 mm yaw arm); the tower root takes 27 mm x 200 N = 5.4 N.m (stress and screw checks in the guide, section 5 step 5).
    Print: base down, tower up, no supports."""
    base = bx(2, 28, -15, 15, 0, 8)
    base = cut(base, *([cyl(2.25, -1, 9, x, 9.0) for x in (8.0, 20.0)] + [cyl(4.2, 4.0, 9, x, 9.0) for x in (8.0, 20.0)]))
    gus = ext(Polygon([(2, 8), (28, 8), (25, 16), (5, 16)]), 8.0); gus.apply_transform(RT(math.pi/2, [1, 0, 0]))          # (x, z) polygon -> y 0..-8
    m = uni(base, bx(5, 25, -8, 0, 8, 41), gus)
    m = cut(m, bx(5, 25, -0.9, 0.01, 31.0, 39.5))
    m = uni(m, *[bx(x0, x0+1.0, -1.2, -0.4, 31.0, 39.5) for x0 in range(6, 24, 2)])
    return cut(m, *[cyl_y(1.25, -6.0, 0.5, x, z, 16) for x, z in BELT_SCREWS])
BELT_SCREWS = [(9.0, 29.0), (21.0, 29.0), (15.0, 23.0)]
def belt_anchor_cap():
    """Local frame as installed on the bar: x 4..26, y 0..7, z 18..41 (rev 5f: was x 5..25, z 24..44; widened to 22 and 23 tall so every wall round a head recess is >= 1.9 mm); its y = 0 face clamps the belt.  3 x M3 clearance 3.2 with a r 3.1 head recess from y 4.5 (M3 x 10).  Print: on its y = 0 face, no supports."""
    m = bx(4, 26, 0, 7, 18, 41); cs = []
    for x, z in BELT_SCREWS: cs += [cyl_y(1.6, -1, 8, x, z, 16), cyl_y(3.1, 4.5, 8, x, z)]
    return cut(m, *cs)

# ------------------------------------------------------------------ 2. mast foot, platform frame, z 0 = plank top
FOOT_HOLES = [(-207.0, 45.0), (-207.0, -45.0), (-165.0, 0.0), (-125.0, 0.0)]
def mast_foot():
    """Platform frame, z 0 = plank top.  Plate x -222..-176, y +-55, 6 thick; tongue 32 wide (y +-16) to x -118 (rear tower slots are at x -105.2..-39.2 in rev 5, so the tongue now ends in free plank);
    socket for the 25.4 mm post at x = -190: cavity 25.8 sq, 3 mm floor, wall 3 (outer 31.8 sq, 36 high); 3 gussets 4 thick (+y, -y, and rearward); 4 x M5 clearance 5.5 with a 10.5 x 3 counterbore at the insert positions (the inserts are in the PLANK).
    Screw M5 x 16: 3 mm floor + 10 mm insert + 3 mm past it.  Print: plate down, socket up, no supports."""
    m = ext(unary_union([sbox(-222, -55, -176, 55), sbox(-176.5, -16, -118, 16)]), 6.0)
    gus = []
    for s in (1, -1):                                              # side gussets: triangle in (y, z), thickness 4 in x
        g = trimesh.creation.extrude_polygon(Polygon([(s*15.9, 6), (s*48.0, 6), (s*15.9, 31)]), 4.0)
        V = g.vertices.copy(); gus.append(trimesh.Trimesh(np.stack([V[:, 2]+POST_X-2, V[:, 0], V[:, 1]], 1), g.faces))
    g = trimesh.creation.extrude_polygon(Polygon([(-205.9, 6), (-221.0, 6), (-205.9, 31)]), 4.0)      # rear gusset: triangle in (x, z), thickness 4 in y
    V = g.vertices.copy(); gus.append(trimesh.Trimesh(np.stack([V[:, 0], V[:, 2]-2, V[:, 1]], 1), g.faces[:, ::-1]))
    for g in gus: g.fix_normals()
    m = uni(m, bx(POST_X-15.9, POST_X+15.9, -15.9, 15.9, 0, 36), *gus)
    cs = [bx(POST_X-POST_FIT/2, POST_X+POST_FIT/2, -POST_FIT/2, POST_FIT/2, 3, 40)]
    for x, y in FOOT_HOLES: cs += [cyl(2.75, -1, 7, x, y), cyl(5.25, 3.0, 7, x, y)]
    return cut(m, *cs)

# ------------------------------------------------------------------ 3. mast head, local z 0 = underside of the plate (697 above the table)
CAMS = [(-365.0, 75.0), (-365.0, -75.0), (-215.0, 75.0), (-215.0, -75.0)]
def mast_head():
    """Platform frame x, y; z 0 = underside of the plate (697 above the table; the post top butts it), plate 6 thick (top face = 703).  Cross arm x -204..-176, y +-90; two camera bars x -380..-170, y = +-75 (20 wide);
    downward webs 4 thick x 20 deep under both bars and under the cross arm; collar for the post top: cavity 25.8 sq 30 deep, wall 3; camera sites x -365 and -215, y +-75: 6.8 hole (1/4-20) + 2 x M3 at +-9 along x (PLACEHOLDER: camera model unknown).
    Print FLIPPED (top face on the bed, webs and collar up), no supports."""
    m = ext(unary_union([sbox(-204, -90, -176, 90), sbox(-380, 65, -170, 85), sbox(-380, -85, -170, -65)]), 6.0)
    m = uni(m, bx(POST_X-15.9, POST_X+15.9, -15.9, 15.9, -30, 0), bx(-380, -170, 73, 77, -20, 0), bx(-380, -170, -77, -73, -20, 0), bx(-192, -188, -90, 90, -20, 0))
    cs = [bx(POST_X-POST_FIT/2, POST_X+POST_FIT/2, -POST_FIT/2, POST_FIT/2, -31, 0.0)]
    for x, y in CAMS: cs += [cyl(3.4, -22, 7, x, y)] + [cyl(1.6, -22, 7, x+d, y, 16) for d in (-9, 9)]
    return cut(m, *cs)

# ------------------------------------------------------------------ 4. Pi box (print frame: X = across (y), Y = height (z), Z = rearward from the post face (x), Z up on the bed)
BOX_W, BOX_H, BOX_D = 126.0, 106.0, 56.0
def pi_box():
    """Local frame X = across (platform y, +-63), Y = height above the box bottom (0..106, platform z 75..181), Z = rearward from the front wall's outer face (0) to the open rear (56); installed front face on the post's rear face x = -202.7, so x = -202.7 - Z.
    Wall 3, front wall 4 (interior 120 x 100 x 52); 4 tie slots 3.4 x 12 in the front wall at X = +-19, Y = 25 and 81; Pi 4 standoffs (58 x 49, pilot 2.2, 5 high) inside, Pi long axis along Y; 4 corner posts 7 x 7 with M3 pilots for the lid;
    vents: 2.2 x 76 slots in both side walls, 2.2 x 100 slots in the top and bottom walls; 12 mm cable hole and a 40 x 8 USB slot in the bottom wall.  Print: front wall DOWN (Z up), open top, no supports.
    NOTE: the outside is 126 x 106 x 56, bigger than the x -243..-203, y +-55, z 75..175 placeholder (that cannot hold a Pi + hub + buck): installed x -258.7..-202.7, y +-63, z 75..181."""
    W, H, D = BOX_W, BOX_H, BOX_D
    m = cut(bx(-W/2, W/2, 0, H, 0, D), bx(-W/2+3, W/2-3, 3, H-3, 4, D+1))
    corners = [(sx*(W/2-6.5), v) for sx in (-1, 1) for v in (6.5, H-6.5)]
    sp = [(-30+dx, 50+dv) for dx in (-24.5, 24.5) for dv in (-29.0, 29.0)]
    m = uni(m, *[bx(x-3.5, x+3.5, v-3.5, v+3.5, 4, D) for x, v in corners])
    for x, v in sp:
        c = trimesh.creation.cylinder(radius=3.0, height=5.5, sections=24); c.apply_translation([x, v, 6.75]); m = uni(m, c)
    cs = []
    for x, v in corners:
        c = trimesh.creation.cylinder(radius=1.25, height=13, sections=16); c.apply_translation([x, v, D-6]); cs.append(c)
    for x, v in sp:
        c = trimesh.creation.cylinder(radius=1.1, height=7, sections=16); c.apply_translation([x, v, 7]); cs.append(c)
    for u in (-19.0, 19.0):
        for v in (25.0, 81.0): cs.append(bx(u-1.7, u+1.7, v-6, v+6, -1, 5.0))
    for k in range(5):
        z0 = 12+k*9.5
        for sx in (-1, 1): cs.append(bx(sx*W/2-2, sx*W/2+2, 15, 91, z0, z0+2.2))
        cs.append(bx(-50, 50, H-4, H+1, z0, z0+2.2)); cs.append(bx(-50, 50, -1, 4, z0, z0+2.2))
    c = trimesh.creation.cylinder(radius=6.0, height=8, sections=32); c.apply_transform(RT(math.pi/2, [1, 0, 0])); c.apply_translation([-40, 2, 28]); cs.append(c)
    cs.append(bx(15, 55, -1, 5, 24, 32))
    c2 = trimesh.creation.cylinder(radius=6.0, height=8, sections=32); c2.apply_transform(RT(math.pi/2, [1, 0, 0])); c2.apply_translation([40, H-2, 28]); cs.append(c2)   # rev 5d: 12 mm hole in the TOP wall for the leads to the DDR-60G-5 above the box
    return cut(m, *cs)
def pi_box_lid():
    """Lid 126 x 106 x 3 for the open rear; 4 x M3 clearance at the corner posts, 5 vent slots.  Print flat."""
    W, H = BOX_W, BOX_H
    cs = [cyl(1.6, -1, 4, sx*(W/2-6.5), v, 16) for sx in (-1, 1) for v in (6.5, H-6.5)] + [bx(-45, 45, 20+k*15, 22.2+k*15, -1, 4) for k in range(5)]
    return cut(bx(-W/2, W/2, 0, H, 0, 3), *cs)

# ------------------------------------------------------------------ 4b. DC converter mount (rev 5d): plate on the post's rear face above the Pi box, plus a printed TS35 DIN-rail section
DC_W, DC_H, DC_T = 92.0, 60.0, 7.0         # plate across (platform y +-46), height (z), thickness
DC_RAIL_L = 60.0
def dc_plate():
    """Mean Well DDR-60G-5 (52.5 x 90 x 58.4 with its clip, DIN clip, 216 g) mount.  LOCAL frame as pi_box: X = across (platform y), Y = height (platform z up), Z = rearward from the plate's front face (0, on the post's rear face x = -202.7) to 7.
    Plate 92 x 60 x 7.  4 tie slots 3.4 x 12 at X = +-38, Y = 12 and 48 (zip ties round the 25.4 post, outside the rail's footprint; the head and tail lie on the rear face beyond the rail ends at X +-30).
    2 pilots 2.6 x 6 deep at X = +-22, Y = 30 for the rail's M3 x 8 screws (the owned M3 x 8 pack: crown 1.5 + 6.5 into the plate, the last 0.5 mm taps past the pilot, 0.5 mm skin kept on the front face; the head sits on the crown inside the hat; self-tapping into PLA).  The rail's centre line is Y = 30: with the plate bottom at z 210 the rail is at z 240 and the unit (90 tall) spans about z 195 to 285, 14 mm above the box top (z 181).
    Print: front face DOWN (Z up), no supports."""
    m = bx(-DC_W/2, DC_W/2, 0, DC_H, 0, DC_T)
    cs = [bx(sx*38.0-1.7, sx*38.0+1.7, v-6, v+6, -1, DC_T+1) for sx in (-1, 1) for v in (12.0, 48.0)]
    for sx in (-1, 1):
        c = trimesh.creation.cylinder(radius=1.3, height=7.0, sections=16); c.apply_translation([sx*22.0, 30.0, DC_T-6.0+3.5]); cs.append(c)     # pilot 2.6, 6 deep from the rear face
    return cut(m, *cs)
def dc_plate_rsd():
    """Mean Well RSD-60G-5 (128 x 60 x 25, screw mount, 290 g) mount: the Pi 5 alternative to dc_plate + dc_rail (rev 5e); fit ONE of the two.  LOCAL frame as dc_plate: X = across (platform y), Y = height (platform z up), Z = rearward from the front face (0, on the post rear face x = -202.7) to 7.
    Plate 140 x 110 x 7.  The unit lies on the rear face, its 128 mm along X (X +-64) and 60 mm along Y at Y 25..85; its four 3.5 mm ear holes (datasheet drawing: 120 x 52 mm centres) are at X = +-60, Y = 29 and 81: pilots 2.6 x 6 deep for M3 x 8 (owned pack; the ear thickness is CHECK).
    2 zip-tie slot pairs 3.4 x 12 at X = +-19, Y = 12 and 98 (below and above the unit, so the tie heads lie on the rear face outside its footprint).  With the plate bottom at z 195 the unit spans z 220 to 280 and x -209.7 to -234.7 (25 deep): 39 mm above the Pi box top (z 181).
    Print: front face DOWN (Z up), no supports."""
    W, H, T = 140.0, 110.0, 7.0
    m = bx(-W/2, W/2, 0, H, 0, T)
    cs = [bx(sx*19.0-1.7, sx*19.0+1.7, v-6, v+6, -1, T+1) for sx in (-1, 1) for v in (12.0, 98.0)]
    for sx in (-1, 1):
        for v in (29.0, 81.0):
            c = trimesh.creation.cylinder(radius=1.3, height=7.0, sections=16); c.apply_translation([sx*60.0, v, T-6.0+3.5]); cs.append(c)
    return cut(m, *cs)
def dc_rail():
    """Printed TS35 x 7.5 DIN-rail section, 60 long (the unit's clip is about 25 wide: the unit is 52.5 wide and may overhang).  LOCAL frame: X = along the rail, Y = across (35 wide), Z = out of the crown (0 = crown face against the plate, up to 7.5 = the lips).
    Hat profile: crown 27 wide x 1.5, walls 1.5, lips 4 wide x 1.0 at z 6.5..7.5 (the standard rail is 1.0 mm steel: the DDR's clip gap is made for that, so a print that is thicker than 1.0 at the lips will not snap on: print a 10 mm test length first).
    2 M3 clearance 3.2 holes through the crown at X = +-22 (the head sits on the crown inside the hat: 7.5 - 1.5 = 6 mm of room).  Print: standing on one END (rail length along Z), no supports, 0.12 to 0.2 layers, 4 perimeters.  If it fails the test: a 60 mm cut of real TS35/7.5 rail (CHECK price) screws on at the same holes."""
    cw, wt, lt = 27.0, 1.5, 1.0
    prof = unary_union([sbox(-cw/2, 0, cw/2, 1.5), sbox(-cw/2, 0, -cw/2+wt, 7.5), sbox(cw/2-wt, 0, cw/2, 7.5), sbox(-17.5, 6.5, -cw/2+wt, 7.5), sbox(cw/2-wt, 6.5, 17.5, 7.5)])
    pts = np.array(prof.exterior.coords)
    m = trimesh.creation.extrude_polygon(prof, DC_RAIL_L)           # profile in (Y, Z), extruded along local z of the mesh = rail X
    # extrude gives profile coords (u, v) = (Y, Zrail), depth along +z = rail X: remap to (X, Y, Z)
    T = np.array([[0, 0, 1, -DC_RAIL_L/2], [1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 0, 1.0]])
    m.apply_transform(T)
    cs = []
    for sx in (-1, 1):
        c = trimesh.creation.cylinder(radius=1.6, height=4, sections=16); c.apply_translation([sx*22.0, 0, 0.75]); cs.append(c)
    return cut(m, *cs)

# ------------------------------------------------------------------ 5. idler spacers, local z 0 = plank underside, down = -z
SLEEVE_L = 14.2                                                      # rev 5g: 11 mm idler bore + 3.2 mm gap to the plank underside
def idler_spacer():
    """ONE sleeve per idler (rev 5g, audit 3 S3).  The idler (20T GT2 smooth, OD 16, flange 18, 11 high, 8 mm bore) hangs from ONE M5 x 25 bolt screwed UP into a flanged M5 insert in the plank underside at the idler axis (A (126, 8), B (190, 8)).
    The sleeve runs the idler's full 11 mm bore AND the 3.2 mm gap above it: OD 7.6 (0.2 mm radial play in the 8 mm bore: the radial location the old 3.2 mm spacer did not give), ID 5.4, 14.2 long, 1.0 thick flange OD 12 at the plank end that bears on the underside.
    Local z 0 = plank underside, down = -z: sleeve z -14.2..0, idler z -14.2..-3.2 (belt z 35.0 = idler middle -8.7), washer 1.0 under the sleeve end (z -15.2..-14.2), bolt head below it.  Bolt stack under the head 1.0 + 14.2 = 15.2, so M5 x 25 puts 9.8 mm of thread in the 10 mm insert (12 mm pilot): never bottoms out.
    If the owned idlers have a 5 mm bore: bolt direct, no sleeve (CHECK the bundle).  Rev 3/4 had a fork with 2 inserts per idler; in rev 5 it cannot work (the top plate would sit on the pulley flange, and at idler B the second insert would be < 16 mm from the front slot edge).
    Print: flange down (the STL is exported FLIPPED, flange at the bed), no supports.  Load: belt side force about 100 to 150 N at 8.7 mm below the plank gives about 250 N on the insert end (tilt), under the 600 N pull test; if it loosens, add a stadium plate and a second insert on the +y side."""
    m = uni(cyl(3.8, -SLEEVE_L, 0, 0, 0, 32), cyl(6.0, -1.0, 0, 0, 0, 32))
    return cut(m, cyl(2.7, -SLEEVE_L-1, 1, 0, 0, 24))

# ------------------------------------------------------------------ 6. servo cradle, local frame: servo output axis at the origin, z 0 = plank top
def servo_cradle():
    """Local frame: servo output axis at the origin = platform (158, -5.1) (shift by it); z 0 = plank top.  Rev 5g (audit 3 S4): the pocket has NO FLOOR, the servo stands on the bare plank (its output boss goes into the 16 mm plank bore), so the servo top is 39.6 above the plank (the repo STL height; the file's 40 mm cap holds, 0.4 mm margin, unmeasured #400).
    Base 60 x 48 x 4 (x +-30, y -24..24) round the pocket, wall block 51 x 30.2 x 16 high (x +-25.5, y +-15.1) with a 46.2 x 25.6 pocket (STS3215 body 45.4 x 24.8 + 0.4 clearance) through the whole part;
    4 zip-tie slots 3.2 x 5 at (+-12, +-17); 3 x M4 clearance 4.5 with an 8.5 x 3 counterbore at (-24, -19.5), (24, -19.5), (0, 19.5) = platform (134, -24.6), (182, -24.6), (158, 14.4) into M4x10 inserts
    (the flange beside the pocket is too narrow for a head on the +-x sides).  Print: pocket up, no supports."""
    SB = (45.4, 24.8)
    m = uni(bx(-30, 30, -24, 24, 0, 4), bx(-25.5, 25.5, -15.1, 15.1, 4, 16))
    cs = [bx(-(SB[0]+0.8)/2, (SB[0]+0.8)/2, -(SB[1]+0.8)/2, (SB[1]+0.8)/2, -1, 17)]
    for x, y in ((-24, -19.5), (24, -19.5), (0, 19.5)): cs += [cyl(2.25, -1, 5, x, y), cyl(4.25, 1.0, 5, x, y)]
    cs += [bx(x-1.6, x+1.6, y-2.5, y+2.5, -1, 5) for x in (-12, 12) for y in (-17, 17)]
    return cut(m, *cs)

from option_d_parts import end_stop
PARTS = {"end_stop": end_stop, "belt_anchor_bar": belt_anchor_bar, "belt_anchor_cap": belt_anchor_cap, "mast_foot": mast_foot, "mast_head": mast_head, "pi_box": pi_box, "pi_box_lid": pi_box_lid,
         "idler_spacer": idler_spacer, "servo_cradle": servo_cradle, "dc_plate": dc_plate, "dc_rail": dc_rail, "dc_plate_rsd": dc_plate_rsd}
PRINT_FLIP = {"idler_spacer"}
PLACE = {
 "end_stop": dict(qty=4, install="one per tube end on the end joist: table x 0..30 (rear) and 3018..3048 (front, same part turned 180 deg about z), tube y = 41 +- 0; z 0 = table top; 2 x #8 x 2-1/2 in through the counterbores at local (0, +-19); print base down, no supports", print_axes=(0, 1, 2)),
 "belt_anchor_bar": dict(qty=2, install="table frame: x from the table end; the front one rotated 180 deg about z (table x 3048 - x); z 0 = table top", print_axes=(0, 1, 2)),
 "belt_anchor_cap": dict(qty=2, install="on the bar: x 4..26, y 0..7, z 18..41", print_axes=(0, 2, 1)),
 "mast_foot": dict(qty=1, install="platform frame, z 0 = plank top, as drawn", print_axes=(0, 1, 2)),
 "mast_head": dict(qty=1, install="platform x, y; z 0 = 697 above the table; PRINT FLIPPED", print_axes=(0, 1, 2)),
 "pi_box": dict(qty=1, install="front face on the post rear face (x = -202.7), bottom at z 75; local X = y, Y = z up, Z = rearward", print_axes=(0, 1, 2)),
 "pi_box_lid": dict(qty=1, install="rear opening", print_axes=(0, 1, 2)),
 "idler_spacer": dict(qty=2, install="STL is in PRINT orientation (flange down); install flange UP against the plank: idler axes at platform (126, 8) and (190, 8); local z 0 = plank underside (43.7 above the table), sleeve 14.2 down", print_axes=(0, 1, 2)),
 "dc_plate": dict(qty=1, install="front face on the post rear face (x = -202.7), plate bottom at z 210; local X = y, Y = z up, Z = rearward; 4 zip ties round the post", print_axes=(0, 1, 2)),
 "dc_plate_rsd": dict(qty=1, install="Pi 5 alternative (RSD-60G-5): front face on the post rear face (x = -202.7), plate bottom at z 195; unit on the rear face at Y 25..85; instead of dc_plate + dc_rail", print_axes=(0, 1, 2)),
 "dc_rail": dict(qty=1, install="crown on the plate rear face (Z 7), centred X 0, Y 30; 2 x M3 x 8 at X +-22", print_axes=(1, 2, 0)),
 "servo_cradle": dict(qty=1, install="origin at platform (158, -5.1), z 0 = plank top", print_axes=(0, 1, 2)),
}
TRUCK_XS = (-72.2, 236.0)                                            # platform x of the truck centres (flange bolts at the truck centre)
TRUCK_BOLT_Y = (14.0, 68.0, -14.0, -68.0)                            # tube y +-41, bolts +-27 from the tube (option_d_parts.truck)
SUPPORT_TRAVEL = 1.0                                                 # the support (-y) rail's bolt slots are 5.8 x 7.8: +-1 mm in y, covering a tube spacing of 82.0 +- 1 (spacer gauge)
LIG_MIN = 4.0                                                        # through-bolt ligament rule (hole edge to plank edge or slot edge); loads in the guide, section 5 step 1
SERVO_BORE = (158.0, -5.1, 8.0)                                      # plank bore for the servo output boss: 16 mm (PLACEHOLDER, measure the boss, #400; the 22 mm hub disc covers it)
def _edge_gap(x, y, ty=0.0, bore=True):
    """smallest distance from the point (x, y +- ty) to the plank edges and the tower slots"""
    best = 1e9
    if bore: best = min(best, math.hypot(x-SERVO_BORE[0], y-SERVO_BORE[1])-SERVO_BORE[2])
    for yy in ((y-ty, y+ty) if ty else (y,)):
        d = min(x-PLANK[0], PLANK[1]-x, PLANK_HALF_Y-abs(yy))
        for (x0, x1) in SLOTS:
            for (y0, y1) in SLOT_Y: d = min(d, math.hypot(max(x0-x, 0, x-x1), max(y0-yy, 0, yy-y1)))
        best = min(best, d)
    return best
def insert_checks():
    """Distance from every plank INSERT (rev 5 list) to the plank edges and tower-slot edges (16 mm rule, centre to edge)."""
    ins = {"mast_foot": FOOT_HOLES, "idler_A_B": [(126.0, 8.0), (190.0, 8.0)], "servo_cradle_M4": [(134.0, -24.6), (182.0, -24.6), (158.0, 14.4)],
           "base_rear": [(PAN-71.2, 35.0), (PAN-71.2, -35.0)], "base_front": [(PAN+30.8, 40.0), (PAN+30.8, -40.0)]}
    return {k: round(min(_edge_gap(x, y) for x, y in pts), 1) for k, pts in ins.items()}      # servo_cradle_M4 is judged by EDGE_MIN_M4 (8 mm: an M4 x 10 insert under 60 N), the others by EDGE_MIN
def through_hole_checks():
    """Ligament (hole or slot edge to plank edge or tower-slot edge) of every THROUGH hole in the plank (rule LIG_MIN).  Truck bolts 5.8 mm: round on the +y guide rail, slotted +-1 mm in y on the -y support rail; the servo bore."""
    out = {}
    for name, ys, ty in (("truck_bolts_guide_rail_round", [y for y in TRUCK_BOLT_Y if y > 0], 0.0), ("truck_bolts_support_rail_slotted", [y for y in TRUCK_BOLT_Y if y < 0], SUPPORT_TRAVEL)):
        out[name] = round(min(_edge_gap(x, y, ty) for x in TRUCK_XS for y in ys)-2.9, 2)
    out["servo_bore_16mm_to_plank_edge_and_slots"] = round(_edge_gap(SERVO_BORE[0], SERVO_BORE[1], bore=False)-SERVO_BORE[2], 1)
    return out
def insert_counts():
    """Heat-set insert counts from the parts lists (audit 3 S9): M5 = 2 per truck bolt row x trucks + base lugs + mast foot + idlers; M4 = cradle."""
    m5 = len(TRUCK_XS)*len(TRUCK_BOLT_Y)//2*1 if False else len(TRUCK_XS)*len(TRUCK_BOLT_Y)
    base = 4; foot = len(FOOT_HOLES); idl = 2; cradle = 3
    return {"M5": m5 + base + foot + idl, "M4": cradle, "M5_breakdown": {"truck_flanges": m5, "base_lugs": base, "mast_foot": foot, "idlers": idl}}
def check(name, m):
    ax = PLACE[name]["print_axes"]; e = m.bounds[1]-m.bounds[0]; ep = [float(e[i]) for i in ax]
    return dict(extent_mm=[round(float(v), 1) for v in e], extent_print_mm=[round(v, 1) for v in ep], watertight=bool(m.is_watertight), volume_cm3=round(float(m.volume)/1000, 2), qty=PLACE[name]["qty"],
                fits={b: bool(max(ep[:2]) <= max(d) and min(ep[:2]) <= min(d)) for b, d in BEDS.items()}, install=PLACE[name]["install"])
if __name__ == "__main__":
    out = pathlib.Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True); rec = {}
    for name, fn in PARTS.items():
        m = fn(); rec[name] = check(name, m)
        if name in PRINT_FLIP: m.apply_transform(RT(math.pi, [1, 0, 0])); m.apply_translation([0, 0, -m.bounds[0][2]])      # exported in PRINT orientation
        m.export(out/f"{name}.stl")
    rec["option_d_parts_regenerated_2026-12-08"] = "rev 5f (audit 2): truck (insert holes 7.0 x 12, 2 mm outer rim notch above z 22 over the table) and pulley60_hub (hub disc 5.2) are CHANGED, tube_saddle regenerates bit-identical. end_stop is CHANGED in rev 5 (carriage, 12-08): through holes r 2.4 at (0, +-19) with 9.4 counterbores from the top (floor z 14); it is open-topped (bore r 11.9 breaks through its 32 mm top)."
    rec["insert_counts"] = insert_counts(); rec["insert_edge_distance_mm_min"] = insert_checks(); rec["rule_mm"] = EDGE_MIN; rec["rule_mm_servo_cradle_M4"] = EDGE_MIN_M4
    rec["through_hole_ligament_mm_min"] = through_hole_checks(); rec["through_rule_mm"] = LIG_MIN
    json.dump(rec, open(out/"parts_check_rev3.json", "w"), indent=1); print(json.dumps(rec, indent=1))
