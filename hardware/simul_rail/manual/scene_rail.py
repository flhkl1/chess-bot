"""Geometry of the on-top rail build (docs/SIMUL_RAIL_BUILD.md): every part as a mesh in mm, world frame
   x along the deck (0 = left end), y across (0 = centre line, beam axis), z up (0 = deck top).
Built from catalogue dimensions (4080 profile, MGN15H, NEMA17, GT2 ...), NOT from CAD files of the real parts; the repo's own printed parts
(hardware/simul_rail/stl) are used where they exist.  python scene_rail.py <outdir>  -> <outdir>/stl/*.stl and <outdir>/parts.json
Layout numbers: deck 10 ft x 14 planks; beam 2500 mm centred on the deck (two 1250 pieces); rails 2460 mm, joints staggered; see DECK and RAIL below."""
import json, sys, math, pathlib
import numpy as np, trimesh
from shapely.geometry import box as sbox, Polygon, Point
from shapely.ops import unary_union

HERE = pathlib.Path(__file__).resolve().parent
REPO = HERE.parents[2]
# ---------------------------------------------------------------- layout constants (mm)
DECK_L, PLANK_W, PLANK_T, N_PLANK = 3048.0, 89.0, 38.0, 14          # 2x4 actual 38 x 89, 10 ft = 3048
DECK_W = PLANK_W*N_PLANK                                             # 1246
XC = DECK_L/2                                                        # 1524: centre of the deck
BEAM_L, BEAM_W, BEAM_H = 2620.0, 80.0, 40.0
BEAM_X0 = XC-BEAM_L/2                                                # 274
RAIL_L = 2460.0; RAIL_X0 = XC-RAIL_L/2                               # 294 .. 2754
RAIL_Y = (-20.0, 20.0)
RAIL_JOINT = {"A": RAIL_X0+1500.0, "B": RAIL_X0+960.0}               # 1794 and 1254: both >= 250 mm from the beam joint at 1524
BLOCK = (58.8, 32.0, 16.0)                                            # MGN15H
PLATE = (300.0, 110.0, 6.0)
Z_RAIL_TOP = BEAM_H+10.0                                              # 50
Z_BLOCK_TOP = Z_RAIL_TOP+6.0                                          # 56
Z_PLATE_TOP = Z_BLOCK_TOP+PLATE[2]                                    # 62
CARRIAGE_X = 2100.0                                                   # plate centre for the drawings
BRACKET_X = [350.0, 830.0, 1300.0, 1750.0, 2230.0, 2710.0]            # 6 per side (12 brackets, 12 M8 inserts); none within 60 mm of the beam joint at XC (1524)
INSERT_M8 = (12.5, 20.0)                                              # assumed OD, length (flanged hex-socket M8 insert)

COL = {"wood": (0.86, 0.74, 0.55), "wood2": (0.78, 0.65, 0.45), "alu": (0.78, 0.80, 0.85), "steel": (0.55, 0.60, 0.66), "dark": (0.13, 0.13, 0.15),
       "print": (1.0, 0.45, 0.05), "blue": (0.1, 0.4, 0.95), "red": (0.85, 0.15, 0.15), "green": (0.15, 0.55, 0.30), "belt": (0.2, 0.2, 0.22), "ply": (0.88, 0.78, 0.55),
       "chain": (0.3, 0.3, 0.34), "rail": (0.70, 0.73, 0.78), "block": (0.45, 0.50, 0.58), "plate": (0.85, 0.86, 0.90), "brass": (0.85, 0.7, 0.3)}
parts = {}


def add(pid, mesh, col, group, note=""):
    parts[pid] = dict(mesh=mesh, col=col, group=group, note=note)


def bx(x0, x1, y0, y1, z0, z1): return trimesh.creation.box(bounds=[[x0, y0, z0], [x1, y1, z1]])


def cyl(p0, p1, r, sec=24):
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float); L = np.linalg.norm(p1-p0); c = trimesh.creation.cylinder(radius=r, height=L, sections=sec)
    z = np.array([0, 0, 1.0]); a = (p1-p0)/L; v = np.cross(z, a); s = np.linalg.norm(v)
    T = np.eye(4)
    if s > 1e-9:
        T[:3, :3] = trimesh.transformations.rotation_matrix(math.asin(min(1, s)) if a@z > 0 else math.pi-math.asin(min(1, s)), v)[:3, :3]
    elif a@z < 0: T[:3, :3] = trimesh.transformations.rotation_matrix(math.pi, [1, 0, 0])[:3, :3]
    T[:3, 3] = (p0+p1)/2; c.apply_transform(T); return c


def merge(ms): return trimesh.util.concatenate(ms)


def extrude_x(poly, x0, x1):
    """polygon in (y, z) extruded along x from x0 to x1"""
    m = trimesh.creation.extrude_polygon(poly, x1-x0)
    # extrude gives (u, v, w) = (y, z, x): rotate so w -> x, u -> y, v -> z
    V = m.vertices.copy(); V2 = np.stack([V[:, 2]+x0, V[:, 0], V[:, 1]], 1)
    return trimesh.Trimesh(V2, m.faces[:, ::-1], process=True)


def rect(y0, y1, z0, z1): return sbox(y0, z0, y1, z1)


def profile_4080():
    """approximate 4080 T-slot profile in (y, z): 80 wide x 40 tall; two slots on the top face (y = +-20), one on each 40 mm side (z = 20), closed underside"""
    body = rect(-40, 40, 0, 40); cuts = []
    for yc in (-20.0, 20.0):
        cuts += [rect(yc-4.1, yc+4.1, 37.0, 40.5), rect(yc-8.0, yc+8.0, 29.5, 37.0)]
    for sg in (-1.0, 1.0):
        y_out, y_mid, y_in = sg*40.5, sg*37.0, sg*29.5
        cuts += [rect(min(y_out, y_mid), max(y_out, y_mid), 20-4.1, 20+4.1), rect(min(y_mid, y_in), max(y_mid, y_in), 20-8.0, 20+8.0)]
    cuts.append(Point(0, 15).buffer(3.4))
    return body.difference(unary_union(cuts))


def build():
    # ---------- deck: 14 planks flat (x along 10 ft), 8 cross rails on edge underneath
    y_edges = [-DECK_W/2+i*PLANK_W for i in range(N_PLANK+1)]
    for i in range(N_PLANK):
        add(f"plank_{i:02d}", bx(0, DECK_L, y_edges[i]+0.6, y_edges[i+1]-0.6, -PLANK_T, 0), COL["wood"] if i % 2 == 0 else COL["wood2"], "deck")
    xr = [40.0+19.0+k*(DECK_L-80.0-38.0)/7 for k in range(8)]
    for k, x in enumerate(xr):
        add(f"xrail_{k}", bx(x-19, x+19, -DECK_W/2, DECK_W/2, -PLANK_T-89.0, -PLANK_T), COL["wood2"], "deck")
    # ---------- beam (two pieces, joint at XC) and its joint plates
    prof = profile_4080()
    add("beam_A", extrude_x(prof, BEAM_X0, XC), COL["alu"], "beam"); add("beam_B", extrude_x(prof, XC, BEAM_X0+BEAM_L), COL["alu"], "beam")
    for sg, nm in ((-1, "L"), (1, "R")):                    # straight joining plates in the side slots (flat plates 40 x 120 x 3 on the side faces)
        add(f"joint_plate_{nm}", bx(XC-60, XC+60, sg*40 if sg > 0 else -40-3, (sg*40+3) if sg > 0 else -40, 8, 32), COL["steel"], "beam")
    # ---------- brackets (14) + inserts (14) + bolts
    ins = []; brk = []; bolts = []
    for k, x in enumerate(BRACKET_X):
        for sg in (-1, 1):
            yb = sg*(BEAM_W/2)
            leg_flat = bx(x-20, x+20, yb if sg > 0 else yb-27, (yb+27) if sg > 0 else yb, 0, 4.0); leg_up = bx(x-20, x+20, yb if sg > 0 else yb-4, (yb+4) if sg > 0 else yb, 0, 36.0)
            m = merge([leg_flat, leg_up]); add(f"bracket_{k}_{'p' if sg > 0 else 'n'}", m, COL["steel"], "brackets")
            yi = sg*(BEAM_W/2+17.0)
            add(f"insert_{k}_{'p' if sg > 0 else 'n'}", merge([cyl([x, yi, -INSERT_M8[1]], [x, yi, 0], INSERT_M8[0]/2-0.3, 20), cyl([x, yi, 0], [x, yi, 1.8], 8.2, 24)]), COL["brass"], "inserts")
            add(f"bolt_{k}_{'p' if sg > 0 else 'n'}", merge([cyl([x, yi, 4.0], [x, yi, 9.0], 6.5, 24), cyl([x, yi, -12], [x, yi, 4.0], 4.0, 16)]), COL["steel"], "bolts")
            add(f"tnut_{k}_{'p' if sg > 0 else 'n'}", bx(x-8, x+8, sg*(BEAM_W/2-7) if sg > 0 else -(BEAM_W/2-7)-12, (sg*(BEAM_W/2-7)+12) if sg > 0 else -(BEAM_W/2-7), 15, 25), COL["steel"], "bolts")
    # ---------- rails + screws + blocks + plate
    def rail(y, x0, x1, pid):
        m = bx(x0, x1, y-7.5, y+7.5, BEAM_H, Z_RAIL_TOP); add(pid, m, COL["rail"], "rails")
        heads = [cyl([x, y, Z_RAIL_TOP-0.2], [x, y, Z_RAIL_TOP+1.4], 2.6, 12) for x in np.arange(x0+30, x1-10, 60.0)]
        add(pid+"_screws", merge(heads), COL["steel"], "rails")
    rail(RAIL_Y[0], RAIL_X0, RAIL_JOINT["A"], "railA_1"); rail(RAIL_Y[0], RAIL_JOINT["A"], RAIL_X0+RAIL_L, "railA_2")
    rail(RAIL_Y[1], RAIL_X0, RAIL_JOINT["B"], "railB_1"); rail(RAIL_Y[1], RAIL_JOINT["B"], RAIL_X0+RAIL_L, "railB_2")
    pan_offset = 48.0                                         # pan axis 48 mm along the rail from the plate centre (layout_Bwood: carriage.pan_axis_in_plate_x)
    cx = CARRIAGE_X
    for i, (dx, dy) in enumerate(((-80, -20), (-80, 20), (80, -20), (80, 20))):
        add(f"block_{i}", bx(cx+dx-BLOCK[0]/2, cx+dx+BLOCK[0]/2, dy-BLOCK[1]/2, dy+BLOCK[1]/2, Z_BLOCK_TOP-BLOCK[2]+2, Z_BLOCK_TOP), COL["block"], "carriage")
    plate = bx(cx-PLATE[0]/2, cx+PLATE[0]/2, -PLATE[1]/2, PLATE[1]/2, Z_BLOCK_TOP, Z_PLATE_TOP); add("plate", plate, COL["plate"], "carriage")
    pol = [cyl([cx+dx, dy, Z_PLATE_TOP-0.2], [cx+dx, dy, Z_PLATE_TOP+1.8], 2.8, 12) for dx in (-80, 80) for dy in (-20, 20)]
    add("plate_screws", merge(pol), COL["steel"], "carriage")
    # ---------- drive (belt beside the beam on the -y side, at plate height; motor on top of the plate's -X end, shaft down through the plate edge)
    yb_ = -47.0; mx, my = cx-128.0, yb_
    add("motor_mount", bx(mx-40, mx+40, my-23, my+23, Z_PLATE_TOP, Z_PLATE_TOP+6), COL["print"], "drive")
    add("motor", bx(mx-21.15, mx+21.15, my-21.15, my+21.15, Z_PLATE_TOP+6, Z_PLATE_TOP+54), COL["dark"], "drive")
    add("motor_shaft_pulley", merge([cyl([mx, my, Z_PLATE_TOP+6], [mx, my, 46.0], 2.5, 12), cyl([mx, my, 55.5], [mx, my, 48.5], 8.0, 20)]), COL["steel"], "drive")
    for nm, ixr in (("A", -98.0), ("B", -158.0)):
        ix = cx+ixr
        add(f"idler_bracket_{nm}", bx(ix-15, ix+15, yb_-12, yb_+12, Z_BLOCK_TOP-20, Z_BLOCK_TOP), COL["print"], "drive")
        add(f"idler_pulley_{nm}", cyl([ix, yb_+9.0, 48.5], [ix, yb_+9.0, 55.5], 8.0, 20), COL["steel"], "drive")
    add("belt", bx(BEAM_X0+60, BEAM_X0+BEAM_L-60, yb_-0.9, yb_+0.9, 49.0, 55.0), COL["belt"], "drive")
    for nm, xx, sg in (("L", BEAM_X0+30, 1), ("R", BEAM_X0+BEAM_L-60, 1)):
        add(f"belt_post_{nm}", bx(xx, xx+30, -62, -40, 8, 55), COL["steel"], "drive")
        add(f"belt_clamp_{nm}", bx(xx, xx+30, yb_-7, yb_+7, 49, 57), COL["print"], "drive")
    # ---------- limits: switches at the beam ends in the side slot (-y side), flags under the plate edge
    for nm, xx in (("L", RAIL_X0-5), ("R", RAIL_X0+RAIL_L-15)):
        add(f"switch_{nm}", bx(xx, xx+20, -48, -40, 14, 26), COL["red"], "limits")
    add("flag_L", bx(cx-PLATE[0]/2-10, cx-PLATE[0]/2+30, -PLATE[1]/2-6, -PLATE[1]/2+4, 14.0, Z_BLOCK_TOP), COL["print"], "limits")
    add("flag_R", bx(cx+PLATE[0]/2-30, cx+PLATE[0]/2+10, -PLATE[1]/2-6, -PLATE[1]/2+4, 14.0, Z_BLOCK_TOP), COL["print"], "limits")
    for nm, xx in (("L", BEAM_X0-6), ("R", BEAM_X0+BEAM_L+6)):
        add(f"bump_{nm}", cyl([xx, 0, 6], [xx, 0, 30], 10, 20), COL["dark"], "limits")
    # ---------- cable chain on top: lane on the +y side, lying flat (30 wide x 15 high), bend R28 in the vertical plane
    xf = XC; L_chain = 1500.0; R = 28.0
    xb = (cx+xf-(L_chain-math.pi*R)) / 2.0
    ylane = (BEAM_W/2+4.0, BEAM_W/2+34.0)
    add("chain_channel", bx(xb-30, xf+30, ylane[0]-2, ylane[1]+2, 0, 2.5), COL["steel"], "chain")
    add("chain_lower", bx(xb, xf, ylane[0], ylane[1], 2.5, 17.5), COL["chain"], "chain")
    add("chain_upper", bx(xb, cx, ylane[0], ylane[1], Z_BLOCK_TOP+0.0, Z_BLOCK_TOP+15.0), COL["chain"], "chain")
    arcs = []
    for a in np.linspace(math.pi/2, -math.pi/2, 10):
        arcs.append(bx(xb-R*math.cos(a)-4, xb-R*math.cos(a)+4, ylane[0], ylane[1], 10+R+R*math.sin(a)-7.5+0, 10+R+R*math.sin(a)+7.5+0))
    add("chain_bend", merge(arcs), COL["chain"], "chain")
    add("chain_bracket", bx(cx-60, cx-30, PLATE[1]/2-6, ylane[1]+4, Z_BLOCK_TOP, Z_PLATE_TOP+9), COL["steel"], "chain")
    # ---------- electronics at the deck end: controller box + 24 V supply
    add("controller_box", bx(2880, 3010, -200, -60, 0, 38), COL["green"], "electronics")
    add("psu", bx(2880, 3010, 60, 260, 0, 50), COL["alu"], "electronics")
    # ---------- short stand-ins used only for the parts-box thumbnails of long parts
    add("th_plank", bx(0, 300, -44.5, 44.5, -PLANK_T, 0), COL["wood"], "thumb"); add("th_xrail", bx(0, 300, -19, 19, 0, 89), COL["wood2"], "thumb")
    add("th_beam", extrude_x(prof, 0, 260), COL["alu"], "thumb")
    add("th_rail", bx(0, 260, -7.5, 7.5, 0, 10), COL["rail"], "thumb")
    add("th_chain", bx(0, 260, 0, 30, 0, 15), COL["chain"], "thumb"); add("th_belt", bx(0, 260, -0.9, 0.9, 0, 6), COL["belt"], "thumb")
    add("th_angle", merge([bx(0, 260, 0, 20, 0, 2.5), bx(0, 260, 0, 2.5, 0, 20)]), COL["steel"], "thumb")
    return parts


def export(out):
    out = pathlib.Path(out); (out/"stl").mkdir(parents=True, exist_ok=True); idx = {}
    for pid, p in parts.items():
        f = out/"stl"/f"{pid}.stl"; p["mesh"].export(f); idx[pid] = dict(stl=str(f), col=p["col"], group=p["group"], bounds=np.round(p["mesh"].bounds, 1).tolist())
    json.dump(dict(parts=idx, consts=dict(DECK_L=DECK_L, DECK_W=DECK_W, XC=XC, BEAM_X0=BEAM_X0, BEAM_L=BEAM_L, RAIL_X0=RAIL_X0, RAIL_L=RAIL_L, RAIL_JOINT=RAIL_JOINT, CARRIAGE_X=CARRIAGE_X, BRACKET_X=BRACKET_X, Z_PLATE_TOP=Z_PLATE_TOP)), open(out/"parts.json", "w"), indent=1)
    return idx


if __name__ == "__main__":
    build(); idx = export(sys.argv[1]); print(len(idx), "parts"); print({k: v["bounds"] for k, v in list(idx.items())[:3]})
