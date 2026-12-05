"""Geometry of option A (V-wheels pinching two 2040 V-slot beams, STS3215 belt drive), everything ON TOP of the 2x4 deck; mm, x along the deck, y across (0 = beam line = centre of plank 7), z up (0 = deck top).
Built from catalogue dimensions (2040 V-slot, 24 mm V-wheel, STS3215 45.4 x 24.8 mm body from the repo's SO-101 STL, GT2 60T), NOT from CAD of the real parts; all positions are a PROPOSAL (docs/SIMUL_RAIL_BUILD.md).
python scene_wheel.py <outdir> -> <outdir>/stl/*.stl and <outdir>/parts.json (same format as scene_rail.py)"""
import json, sys, math, pathlib
import numpy as np, trimesh
from shapely.geometry import Polygon, Point
from shapely.ops import unary_union
import scene_rail as S
from scene_rail import add, bx, cyl, merge, extrude_x, rect, COL, parts
HERE = pathlib.Path(__file__).resolve().parent
DECK_L, PLANK_W, PLANK_T, N_PLANK = S.DECK_L, S.PLANK_W, S.PLANK_T, S.N_PLANK
DECK_W = PLANK_W*N_PLANK; XC = S.XC
Y0 = -DECK_W/2                                        # the seam between planks 6 and 7 is y = 0 (the beam line)
LBEAM = 60.0                                          # beam centre lines at y = +-60 (L = 60 mm lever of the stiffness model)
BEAM_X0, BEAM_L = 214.0, 2620.0; BEAM_X1 = BEAM_X0+BEAM_L
JOINTS = {"P": [1214.0, 2214.0], "N": [834.0, 1834.0]}  # +y line and -y line; staggered by 380 mm
BR_X = [270.0, 590.0, 910.0, 1230.0, 1550.0, 1870.0, 2190.0, 2510.0, 2790.0]   # 9 L-brackets per beam on the INNER lower slot (feet point into the gap)
Z_WH = 30.0                                           # wheel mid-height (upper side slot)
Z_PU = 56.0; Z_PT = 62.0                              # plate underside / top
CARRIAGE_X = 1800.0                                   # plate centre for the drawings
WHEEL_DX = [-132.0, -106.0, -80.0, -54.0, -28.0, -2.0, 34.0, 60.0, 86.0]   # 9 wheel bolts per beam, avoiding the base lugs at x = 17.2 and 119.2 (plate coordinates)
WHEEL_Y = 38.0                                        # wheel centres: 50 (beam inner face) - 12 (wheel radius)
SERVO_X = -110.0; BELT_Y = -5.0; BELT_LINE = 17.0     # servo/pulley centre y = -5; the belt runs along y = +17 (tangent to the +y side of both idlers)
INSERT_M5 = (8.0, 10.0)


def profile_2040():
    """approximate 2040 V-slot (y, z): 20 wide x 40 tall on edge, V-slot grooves on the top face and the two slots (z = 10, 30) of each side face"""
    body = rect(-10, 10, 0, 40); cuts = []
    cuts += [Polygon([(-7.2, 40.5), (-3.1, 36.0), (3.1, 36.0), (7.2, 40.5)]), rect(-3.1, 3.1, 31.0, 36.1), rect(-5.5, 5.5, 26.5, 31.0)]
    for sg in (-1.0, 1.0):
        for zc in (10.0, 30.0):
            cuts += [Polygon([(sg*10.5, zc-7.2), (sg*6.4, zc-3.1), (sg*6.4, zc+3.1), (sg*10.5, zc+7.2)]), rect(min(sg*4.5, sg*6.4), max(sg*4.5, sg*6.4), zc-5.5, zc+5.5)]
    cuts.append(Point(0, 20).buffer(2.1))
    res = body.difference(unary_union(cuts))
    return max(res.geoms, key=lambda g: g.area) if hasattr(res, 'geoms') else res


def plate_poly(L=300.0, W=140.0):
    from shapely.geometry import box
    holes = []
    for dx in WHEEL_DX:
        for sg in (-1, 1): holes.append(Point(dx, sg*WHEEL_Y).buffer(2.75))
    for x, y in ((119.2, 35.0), (119.2, -35.0), (17.2, 40.0), (17.2, -40.0)): holes.append(Point(x, y).buffer(2.75))     # base lugs, arm facing along the beams, pan axis 48 mm ahead of the plate centre
    holes.append(Point(SERVO_X, BELT_Y).buffer(5.0))                                                                       # servo output boss
    for dx in (SERVO_X-18, SERVO_X+18): holes += [Point(dx, BELT_Y+8).buffer(1.7), Point(dx, BELT_Y-8).buffer(1.7)]         # cradle screws M3
    return box(-L/2, -W/2, L/2, W/2).difference(unary_union(holes))


def build():
    y_edges = [Y0+i*PLANK_W for i in range(N_PLANK+1)]
    for i in range(N_PLANK):
        add(f"plank_{i:02d}", bx(0, DECK_L, y_edges[i]+0.6, y_edges[i+1]-0.6, -PLANK_T, 0), COL["wood"] if i % 2 == 0 else COL["wood2"], "deck")
    xr = [40.0+19.0+k*(DECK_L-80.0-38.0)/7 for k in range(8)]
    for k, x in enumerate(xr): add(f"xrail_{k}", bx(x-19, x+19, y_edges[0], y_edges[-1], -PLANK_T-89.0, -PLANK_T), COL["wood2"], "deck")
    prof = profile_2040()
    for ln, sg in (("P", 1), ("N", -1)):
        xs = [BEAM_X0]+JOINTS[ln]+[BEAM_X1]
        for i in range(3):
            m = extrude_x(prof, xs[i], xs[i+1]); m.apply_translation([0, sg*LBEAM, 0]); add(f"beam_{ln}{i}", m, COL["alu"], "beam")
        for j, xj in enumerate(JOINTS[ln]):                                       # straight joining plate on the OUTER upper slot (z 30), spans the joint
            y_o = sg*(LBEAM+10)
            add(f"joint_{ln}{j}", bx(xj-40, xj+40, min(y_o, y_o+sg*3), max(y_o, y_o+sg*3), 22, 38), COL["steel"], "beam")
        for k, x in enumerate(BR_X):                                              # L-bracket 20 x 20 x 3 on the OUTER lower slot, foot on the deck, M5 insert in the plank
            yf = sg*(LBEAM-10)                                                    # inner face of the beam; the leg lies against it, the foot points INTO the gap (nothing sticks out on the board side)
            leg = bx(x-10, x+10, min(yf, yf-sg*3), max(yf, yf-sg*3), 0, 20); foot = bx(x-10, x+10, min(yf, yf-sg*15), max(yf, yf-sg*15), 0, 3)
            add(f"bracket_{ln}{k}", merge([leg, foot]), COL["steel"], "brackets")
            yi = sg*(LBEAM-10-8)
            add(f"insert_{ln}{k}", merge([cyl([x, yi, -INSERT_M5[1]], [x, yi, 0], INSERT_M5[0]/2-0.2, 16), cyl([x, yi, 0], [x, yi, 1.4], 6.2, 20)]), COL["brass"], "inserts")
            add(f"bolt_{ln}{k}", merge([cyl([x, yi, 3.0], [x, yi, 6.0], 4.0, 20), cyl([x, yi, -8], [x, yi, 3.0], 2.5, 12)]), COL["steel"], "bolts")
            add(f"tnut_{ln}{k}", bx(x-5, x+5, sg*(LBEAM-10+4)-5, sg*(LBEAM-10+4)+5, 7, 13), COL["steel"], "bolts")
    # ---------- carriage plate on 18 wheels (9 per beam, vertical axes, pinching the INNER faces at z = 30), plate underside z = 56
    cx = CARRIAGE_X
    pl = S.trimesh.creation.extrude_polygon(plate_poly(), Z_PT-Z_PU); pl.apply_translation([cx, 0, Z_PU]); add("plate", pl, COL["plate"], "carriage")
    wl, hw = [], []
    for ln, sg in (("P", 1), ("N", -1)):
        for i, dx in enumerate(WHEEL_DX):
            wx, wy = cx+dx, -sg*WHEEL_Y*-1 if False else (LBEAM-WHEEL_Y)*sg
            add(f"wheel_{ln}{i}", merge([cyl([wx, wy, Z_WH-5], [wx, wy, Z_WH+5], 12.0, 28)]), COL["dark"], "wheels")
            add(f"wbolt_{ln}{i}", merge([cyl([wx, wy, Z_PT], [wx, wy, Z_PT+3.5], 4.2, 16), cyl([wx, wy, Z_WH-8], [wx, wy, Z_PT], 2.5, 12), cyl([wx, wy, Z_PU-6], [wx, wy, Z_PU], 5.5, 20), cyl([wx, wy, Z_WH+5], [wx, wy, Z_PU-6], 4.0, 6), cyl([wx, wy, Z_WH-8], [wx, wy, Z_WH-5], 4.5, 6)]), COL["steel"], "wheels")
    # ---------- drive: STS3215 on top of the plate at the rear, shaft down through the plate to a 60T GT2 pulley under the plate; belt at y = -5 in the corridor between the wheels
    sx, sy = cx+SERVO_X, BELT_Y
    add("servo_cradle", bx(sx-30, sx+30, sy-19, sy+19, Z_PT, Z_PT+4), COL["print"], "drive")
    add("servo", bx(sx-22.7, sx+22.7, sy-12.4, sy+12.4, Z_PT+5, Z_PT+5+35), COL["dark"], "drive")
    add("servo_hub", merge([cyl([sx, sy, Z_PU-24], [sx, sy, Z_PT], 4.0, 16), cyl([sx, sy, Z_PU-4], [sx, sy, Z_PU], 11.0, 24)]), COL["print"], "drive")
    add("pulley60", merge([cyl([sx, sy, Z_PU-24], [sx, sy, Z_PU-16], 19.0, 48), cyl([sx, sy, Z_PU-25], [sx, sy, Z_PU-24], 21.0, 48), cyl([sx, sy, Z_PU-16], [sx, sy, Z_PU-15], 21.0, 48)]), COL["steel"], "drive")
    zb = Z_PU-20.0                                          # belt centre z = 36 (pulley z 32..40)
    for nm, ix in (("A", 32.0), ("B", -32.0)):
        add(f"idler_pulley_{nm}", cyl([sx+ix, sy+14.0, zb-4], [sx+ix, sy+14.0, zb+4], 8.0, 20), COL["steel"], "drive")
        add(f"idler_bracket_{nm}", bx(sx+ix-12, sx+ix+12, sy+14.0-12, sy+14.0+12, Z_PU-6, Z_PU), COL["print"], "drive")
        add(f"idler_post_{nm}", cyl([sx+ix, sy+14.0, zb+4], [sx+ix, sy+14.0, Z_PU-6], 2.5, 10), COL["steel"], "drive")
    add("belt", bx(BEAM_X0+30, BEAM_X1-30, BELT_LINE-0.9, BELT_LINE+0.9, zb-3, zb+3), COL["belt"], "drive")
    for nm, xx in (("L", BEAM_X0+36), ("R", BEAM_X1-66)):
        add(f"anchor_bar_{nm}", bx(xx, xx+30, -LBEAM, LBEAM, 40, 43), COL["steel"], "drive")
        add(f"belt_clamp_{nm}", bx(xx, xx+30, BELT_LINE-7, BELT_LINE+7, 32, 40), COL["print"], "drive")
    # ---------- hard stops: rubber bumper posts on the top slot of both beams, one pair at each end (the plate edge z 56..62 hits them)
    for nm, xx in (("L", BEAM_X0+12), ("R", BEAM_X1-12)):
        for ln, sg in (("P", 1), ("N", -1)):
            add(f"stop_{nm}{ln}", cyl([xx, sg*LBEAM, 40], [xx, sg*LBEAM, 63], 6.0, 20), COL["dark"], "limits")
    # ---------- cable chain INSIDE the gap (nothing beside the beams): a mini chain 10 x 15 inner, bend R28 (outer ASSUMED 14 wide x 21 high on its side), flat on the deck.
    # Ground run at y = -35.5 from the fixed end F (x = 500) forward, UNDER the plate (below the wheels, belt and pulley: top z 21); the moving run at y = +35.5 comes back from the bend to the plate's FRONT edge,
    # so the bend is always ahead of the plate (outside its footprint); moving end on a riser to the plate underside.
    Lp = 2316.0; F = 500.0; C_ = cx+150.0; d = C_-F; lg = (Lp+d)/2.0; lm = (Lp-d)/2.0; B_ = F+lg; yg, ym = -35.5, 35.5; W_c, H_c = 14.0, 21.0
    add("chain_channel", bx(F-12, F+12, yg-12, yg+12, 0, 4), COL["steel"], "chain")
    add("chain_lower", bx(F, B_, yg-W_c/2, yg+W_c/2, 0, H_c), COL["chain"], "chain")
    add("chain_upper", bx(C_, B_, ym-W_c/2, ym+W_c/2, 0, H_c), COL["chain"], "chain")
    rc = (ym-yg)/2.0; yc0 = (ym+yg)/2.0; arcs = []
    for a in np.linspace(-math.pi/2, math.pi/2, 12):
        arcs.append(bx(B_+rc*math.cos(a)-W_c/2, B_+rc*math.cos(a)+W_c/2, yc0+rc*math.sin(a)-W_c/2, yc0+rc*math.sin(a)+W_c/2, 0, H_c))
    add("chain_bend", merge(arcs), COL["chain"], "chain")
    add("chain_bracket", bx(C_-14, C_, ym-7, ym+7, H_c-3, Z_PU), COL["steel"], "chain")
    # ---------- printed ramp over every bracket foot (3 mm step) so that the chain slides over it: wedge 6 mm high at the leg, 0 at 24 mm out
    for ln, sg in (("P", 1), ("N", -1)):
        for k, x in enumerate(BR_X):
            yf = sg*(LBEAM-10)
            poly = Polygon([(yf-sg*3, 0), (yf-sg*3, 6.0), (yf-sg*24, 0)])
            add(f"ramp_{ln}{k}", extrude_x(poly, x-10, x+10), COL["print"], "brackets")
    # ---------- short stand-ins for the parts-box thumbnails
    add("th_plank", bx(0, 300, -44.5, 44.5, -PLANK_T, 0), COL["wood"], "thumb"); add("th_xrail", bx(0, 300, -19, 19, 0, 89), COL["wood2"], "thumb")
    add("th_beam", extrude_x(prof, 0, 260), COL["alu"], "thumb"); add("th_chain", bx(0, 260, 0, 30, 0, 15), COL["chain"], "thumb"); add("th_belt", bx(0, 260, -0.9, 0.9, 0, 6), COL["belt"], "thumb")
    add("th_angle", merge([bx(0, 260, 0, 20, 0, 2.5), bx(0, 260, 0, 2.5, 0, 20)]), COL["steel"], "thumb")
    return parts


def export(out):
    out = pathlib.Path(out); (out/"stl").mkdir(parents=True, exist_ok=True); idx = {}
    for pid, p in parts.items():
        f = out/"stl"/f"{pid}.stl"; p["mesh"].export(f); idx[pid] = dict(stl=str(f), col=p["col"], group=p["group"], bounds=np.round(p["mesh"].bounds, 1).tolist())
    consts = dict(CHAIN_F=500.0, CHAIN_LP=2316.0, DECK_L=DECK_L, DECK_W=DECK_W, XC=XC, BEAM_X0=BEAM_X0, BEAM_L=BEAM_L, JOINTS=JOINTS, CARRIAGE_X=CARRIAGE_X, BR_X=BR_X, LBEAM=LBEAM, Z_PT=Z_PT, Z_PU=Z_PU, WHEEL_DX=WHEEL_DX, Y0=Y0)
    json.dump(dict(parts=idx, consts=consts), open(out/"parts.json", "w")); return idx


if __name__ == "__main__":
    build(); idx = export(sys.argv[1]); print(len(idx), "parts")
