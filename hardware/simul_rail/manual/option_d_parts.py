"""Printed parts of option D (MPCNC pattern: 608 bearings in printed trucks on 3/4 in EMT conduit): truck, tube saddle, GT2 pulley with horn hub, end stop. mm; x along the tube.  python3 option_d_parts.py <outdir> -> STLs + parts_check_d.json
ESTIMATES / UNTESTED: bearing pocket sizes, preload screws, tooth shape. Tube OD 23.4 (3/4 in EMT, measure yours)."""
import sys, json, math, pathlib
import numpy as np, trimesh
from shapely.geometry import Polygon, Point, box as sbox
from shapely.ops import unary_union
BEDS = {"X1C": (256, 256), "MK3S+": (250, 210)}
TUBE_OD = 23.4; BORE_R = 13.8; BR_R = TUBE_OD/2+11.0          # bearing centre radius: tube surface + race radius 11 = 22.7
def ext(poly, h, z0=0.0):
    m = trimesh.creation.extrude_polygon(poly, h); m.apply_translation([0, 0, z0]); return m
def rot_x(m, a): m.apply_transform(trimesh.transformations.rotation_matrix(a, [1, 0, 0])); return m
AX = 30.0                                                                                  # tube axis height above the table (mm)
FL = 12.0                                                                                  # truck flange (platform contact) height above the tube axis
HALF_W = 34.0; ROW_X = (14.0, 50.0); AXL = 12.5; SEAT = 7.2                                # truck half width (outboard face), bearing rows, axle half length (M8 x 25), counterbore seat |u|
def truck():
    """68 wide (y +-34) x 64 long (x); bore 27.6 for the tube; 2 rows of 3 bearings (608, 24 x 8.6 window) at 90/210/330 degrees (no bearing straight below, so the truck can sit 2 mm above the table); rows 36 mm apart;
    M8 x 25 axles on the tangent (head inward on the lower pair, nut outward), counterbores for head and nut; the TOP bearing of each row sits in a radial slot with 2 M3 preload screws;
    a 17 mm wide tower goes up through a slot in the plywood, the flange at +12 above the axis carries the platform on 2 x M5 heat-set inserts (x = 32, y = +-27);
    a channel y +-8.5 under the tube lets the clip saddle (13 wide) pass."""
    outline = Polygon([(-HALF_W, FL), (-17, FL), (-17, 41), (17, 41), (17, FL), (HALF_W, FL), (HALF_W, -8), (32, -8), (32, -15.2), (24, -28), (-24, -28), (-32, -15.2), (-32, -8), (-HALF_W, -8)])     # (y, z); rev 5f (audit 2 M9): a 2 mm rim notch: the outer wall's lowest edge is z -8 (22 above the table) for |y| 32..34, so the outer wall (|y| 75) clears a board top (20) by 2 mm for a board edge as close as y = 73; the full corner lift (z -5) cut the nut-pocket wall away and was rejected
    body = ext(outline, 64.0); V = body.vertices.copy(); body = trimesh.Trimesh(np.stack([V[:, 2], V[:, 0], V[:, 1]], 1), body.faces)      # extrude axis z -> x (cyclic: orientation kept)
    cuts = []
    bore = trimesh.creation.cylinder(radius=BORE_R, height=80, sections=64); bore.apply_transform(trimesh.transformations.rotation_matrix(math.pi/2, [0, 1, 0])); bore.apply_translation([32, 0, 0]); cuts.append(bore)
    ch = trimesh.creation.box([80, 17.0, 40.0]); ch.apply_translation([32, 0, -20.0]); cuts.append(ch)                                          # channel under the tube for the saddle
    for xr in ROW_X:
        for k in range(3):
            th = math.radians(90+120*k); al = th-math.pi/2
            win = trimesh.creation.box([24.0, 8.6, 40.0]); win.apply_translation([0, 0, 5+20]); rot_x(win, al); win.apply_translation([xr, 0, 0]); cuts.append(win)
            slot_len = 12.0 if (k == 0) else 8.4                                                                                                     # the top bearing gets a radial slot (preload travel 3.6)
            ax = trimesh.creation.box([8.4, 36.0, slot_len]); ax.apply_translation([0, 0, BR_R+(slot_len-8.4)/2]); rot_x(ax, al); ax.apply_translation([xr, 0, 0]); cuts.append(ax)
            for sgn in (-1, 1):                                                                                                                      # counterbores: head or nut seat at |u| = 7.2, mouth outwards
                if k == 0: cb = trimesh.creation.box([15.0, 12.8, 15.0+(slot_len-8.4)]); cb.apply_translation([0, sgn*(SEAT+6.4), BR_R+(slot_len-8.4)/2])
                else:
                    cb = trimesh.creation.cylinder(radius=7.5, height=12.8, sections=32); cb.apply_transform(trimesh.transformations.rotation_matrix(math.pi/2, [1, 0, 0])); cb.apply_translation([0, sgn*(SEAT+6.4), BR_R])
                rot_x(cb, al); cb.apply_translation([xr, 0, 0]); cuts.append(cb)
        for s in (-1, 1):
            sc = trimesh.creation.cylinder(radius=1.4, height=24, sections=16)
            sc.apply_translation([0, s*8.0, 0]); sc.apply_translation([0, 0, BR_R+12.0+4.0]); sc.apply_translation([xr, 0, 0]); cuts.append(sc)           # M3 preload screws, radial from the top
    for s in (-1, 1):
        h = trimesh.creation.cylinder(radius=3.5, height=12.0, sections=24); h.apply_translation([32.0, s*27.0, FL-6.0]); cuts.append(h)               # rev 5f (audit 2 M1): M5 heat-set insert holes 7.0 x 12 deep from the flange face (the owned flanged M5 x 10 insert is 10 long: 2 mm of melt pool below it), bolt M5 x 30
    m = body
    for c in cuts: m = m.difference(c, engine="manifold")
    return m
def truck_fit():
    """Where the bolt heads, nuts and the lowest points of the truck are (mm, truck frame: y across, z up from the tube axis). Head on the end of the lower axles that is nearer the centre line."""
    out = {}
    for deg in (210, 330, 90):
        th = math.radians(deg); al = th-math.pi/2; c = (BR_R*math.cos(th), BR_R*math.sin(th)); t = (math.cos(al), math.sin(al))
        ends = []
        for sgn in (-1, 1):
            p = lambda u, R: (c[0]+sgn*u*t[0], c[1]+sgn*u*t[1], R*math.sqrt(1-t[0]**2), R*math.sqrt(1-t[1]**2))      # centre y, z, half extent y, z of a disc of radius R normal to the axle
            ends.append((sgn, p(AXL, 7.2), p(AXL+2.7, 7.2), p(AXL+5.3, 4.0)))
        out[deg] = ends
    c330 = out[330]; head = min(c330, key=lambda e: abs(e[1][0])); nut = max(c330, key=lambda e: abs(e[1][0]))                         # head end: nearer the centre line
    hy = abs(head[1][0])-head[1][2]; ny = max(abs(nut[2][0])+nut[2][2], abs(nut[3][0])+nut[3][2]); zmin = min(e[1][1]-e[1][3] for e in c330+out[210])
    return dict(head_inner_y_min=round(hy, 1), nut_outer_y_max=round(ny, 1), lowest_z=round(zmin, 1), gap_to_table_mm=round(AX+zmin, 1), saddle_half_width=6.5, head_to_saddle_mm=round(hy-6.5, 1))
def saddle(w=13.0, l=40.0):
    """Tube saddle: a 13 wide web (the truck's channel is 17) with a cradle for the tube and 2 x M5 pan-head counterbores; the tube is bonded to it. Screwed down BEFORE the tube goes on."""
    m = trimesh.creation.box([l, w, AX]); m.apply_translation([0, 0, AX/2])
    cradle = trimesh.creation.cylinder(radius=TUBE_OD/2+0.2, height=l+4, sections=64); cradle.apply_transform(trimesh.transformations.rotation_matrix(math.pi/2, [0, 1, 0])); cradle.apply_translation([0, 0, AX]); m = m.difference(cradle, engine="manifold")
    for s in (-1, 1):
        h = trimesh.creation.cylinder(radius=2.75, height=80, sections=24); h.apply_translation([s*12.5, 0, 0]); m = m.difference(h, engine="manifold")
        cb = trimesh.creation.cylinder(radius=4.6, height=20, sections=24); cb.apply_translation([s*12.5, 0, AX-11.9+10-4.0]); m = m.difference(cb, engine="manifold")            # head recess 4 deep below the cradle bottom
    return m
HUB_DZ = 1.2          # rev 5f (audit 2 M12): hub disc 5.2 thick instead of 4.0, so the belt zone centre is 8.7 below the plank underside = belt z 35.0 at 18.3 mm ply (was 7.5 below = 36.2)
def pulley60():
    """GT2-like 60 tooth pulley (pitch 2 mm, pitch radius 19.1, tooth roots as 0.75 mm round grooves; teeth UNTESTED: try a printed 10 tooth strip with the belt first), 7 mm belt zone, 1 mm flanges r 21, 4 mm hub disc r 11 with 4 x M3 on a 16 mm circle for the servo horn (PLACEHOLDER pattern)"""
    ro = 18.85; pts = []
    teeth = unary_union([Point(0, 0).buffer(ro, 128)]+[])
    grooves = [Point((ro+0.05)*math.cos(2*math.pi*i/60), (ro+0.05)*math.sin(2*math.pi*i/60)).buffer(0.8, 24) for i in range(60)]
    disc = teeth.difference(unary_union(grooves)); m = ext(disc, 7.0, 4.0+HUB_DZ)
    parts = [m, ext(Point(0, 0).buffer(21.0, 96), 1.0, 3.0+HUB_DZ), ext(Point(0, 0).buffer(21.0, 96), 1.0, 11.0+HUB_DZ), ext(Point(0, 0).buffer(11.0, 64), 4.0+HUB_DZ, 0.0)]
    m = trimesh.util.concatenate(parts)
    m = trimesh.boolean.union(parts, engine="manifold")
    for a in range(4):
        h = trimesh.creation.cylinder(radius=1.6, height=40, sections=16); h.apply_translation([8*math.cos(math.pi/2*a), 8*math.sin(math.pi/2*a), 0]); m = m.difference(h, engine="manifold")
    c = trimesh.creation.cylinder(radius=4.5, height=40, sections=24); m = m.difference(c, engine="manifold")
    return m
CB_FLOOR = 14.0                                                                            # end stop counterbore floor above the table top (mm)
def end_stop():
    m = trimesh.creation.box([30, 50, AX+2]); m.apply_translation([0, 0, (AX+2)/2])
    for s in (-1, 1):                                                                          # rev 5 (carriage, 12-08): THROUGH holes for #8 wood screws + counterbore from the top (they were blind 2 mm below the top)
        h = trimesh.creation.cylinder(radius=2.4, height=60, sections=24); h.apply_translation([0, s*19.0, 0]); m = m.difference(h, engine="manifold")           # 4.8 clearance for the #8 shank (4.2)
        cb = trimesh.creation.cylinder(radius=4.7, height=(AX+2)-CB_FLOOR+1.0, sections=32); cb.apply_translation([0, s*19.0, CB_FLOOR+((AX+2)-CB_FLOOR+1.0)/2]); m = m.difference(cb, engine="manifold")
        nt = trimesh.creation.box([9.4, 8.0, (AX+2)-CB_FLOOR+1.0]); nt.apply_translation([0, s*(19.0+4.0), CB_FLOOR+((AX+2)-CB_FLOOR+1.0)/2]); m = m.difference(nt, engine="manifold")   # the pocket is open to the outer side face (a 1.3 mm outer wall would not print); 9.4 head pocket, floor z 14, leaves 14 mm of plastic under the head
    t = trimesh.creation.cylinder(radius=11.9, height=34, sections=48); t.apply_transform(trimesh.transformations.rotation_matrix(math.pi/2, [0, 1, 0])); t.apply_translation([0, 0, AX]); m = m.difference(t, engine="manifold")
    pocket = trimesh.creation.box([8, 40, 14]); pocket.apply_translation([11, 0, AX-8]); m = m.difference(pocket, engine="manifold")                        # 8 mm slot for a rubber bumper
    return m
if __name__ == "__main__":
    out = pathlib.Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True); rec = {}
    for name, fn in (("truck", truck), ("tube_saddle", saddle), ("pulley60_hub", pulley60), ("end_stop", end_stop)):
        m = fn(); m.export(out/f"{name}.stl"); ext_ = (m.bounds[1]-m.bounds[0]).tolist()
        rec[name] = dict(extent_mm=[round(e, 1) for e in ext_], watertight=bool(m.is_watertight), volume_cm3=round(float(m.volume)/1000, 2), fits={b: bool(max(ext_[:2]) <= max(d) and min(ext_[:2]) <= min(d)) for b, d in BEDS.items()})
    rec["truck_fit"] = truck_fit(); json.dump(rec, open(out/"parts_check_d.json", "w"), indent=1); print(json.dumps(rec, indent=1))
