"""Printed parts of option D (MPCNC pattern: 608 bearings in printed trucks on 3/4 in EMT conduit): truck, tube clip (base + cap), GT2 pulley with horn hub, end stop. mm; x along the tube.  python3 option_d_parts.py <outdir> -> STLs + parts_check_d.json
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
def truck():
    """76 wide x 68 tall x 62 long block; bore 27.6 for the tube; 2 rows of 3 bearings (608, 24 x 8.6 window) at 120 degrees, rows 36 mm apart, the rows staggered 60 degrees; M8 axles tangent;
    the TOP bearing of each row sits in a radial slot with 2 M3 preload screws; 4 M5 platform holes through the block at y = +-34"""
    outline = Polygon([(-38, 38), (38, 38), (38, -10), (25, -30), (-25, -30), (-38, -10)])           # (y, z); bottom 30 below the tube axis
    body = ext(outline, 62.0); V = body.vertices.copy(); body = trimesh.Trimesh(np.stack([V[:, 2], V[:, 0], V[:, 1]], 1), body.faces)      # extrude axis z -> x (cyclic: orientation kept)
    cuts = []
    bore = trimesh.creation.cylinder(radius=BORE_R, height=80, sections=64); bore.apply_transform(trimesh.transformations.rotation_matrix(math.pi/2, [0, 1, 0])); bore.apply_translation([31, 0, 0]); cuts.append(bore)
    for xr, base_deg in ((13.0, 90), (49.0, 30)):
        for k in range(3):
            th = math.radians(base_deg+120*k); al = th-math.pi/2
            win = trimesh.creation.box([24.0, 8.6, 40.0]); win.apply_translation([0, 0, 5+20]); rot_x(win, al); win.apply_translation([xr, 0, 0]); cuts.append(win)       # window from r = 5 outwards
            slot_len = 12.0 if (k == 0) else 8.4                                                                                                     # the first (top-most) bearing of each row gets a radial slot
            ax = trimesh.creation.box([8.4, 60.0, slot_len]); ax.apply_translation([0, 0, BR_R+(slot_len-8.4)/2]); rot_x(ax, al); ax.apply_translation([xr, 0, 0]); cuts.append(ax)  # axle hole/slot along the tangent
    for xr, base_deg in ((13.0, 90), (49.0, 30)):
        th = math.radians(base_deg); al = th-math.pi/2
        for s in (-1, 1):
            sc = trimesh.creation.cylinder(radius=1.4, height=24, sections=16); sc.apply_translation([0, 0, 0]); sc.apply_transform(trimesh.transformations.rotation_matrix(0, [1, 0, 0]))
            sc.apply_translation([0, s*8.0, 0]); sc.apply_translation([0, 0, BR_R+12.0+4.0]); rot_x(sc, al); sc.apply_translation([xr, 0, 0]); cuts.append(sc)                    # M3 preload screw holes (radial, 8 mm either side of the window)
    for xr in (13.0, 49.0):
        for s in (-1, 1):
            h = trimesh.creation.cylinder(radius=2.75, height=90, sections=24); h.apply_translation([xr, s*34.0, 0]); cuts.append(h)                                      # M5 platform holes (vertical)
    m = body
    for c in cuts: m = m.difference(c, engine="manifold")
    return m
def clip_base(axis_h=32.0, w=50.0, l=30.0):
    prof = Polygon([(-w/2, 0), (w/2, 0), (w/2, 14), (14, axis_h-4), (-14, axis_h-4), (-w/2, 14)])        # (y, z) pedestal
    m = ext(prof, l); V = m.vertices.copy(); m = trimesh.Trimesh(np.stack([V[:, 2]-l/2, V[:, 0], V[:, 1]], 1), m.faces)
    cradle = trimesh.creation.cylinder(radius=TUBE_OD/2+0.25, height=l+4, sections=48); cradle.apply_transform(trimesh.transformations.rotation_matrix(math.pi/2, [0, 1, 0])); cradle.apply_translation([0, 0, axis_h])
    m = m.difference(cradle, engine="manifold")
    for s in (-1, 1):
        for h in (trimesh.creation.cylinder(radius=2.75, height=40, sections=24), ):
            h.apply_translation([0, s*19.0, 0]); m = m.difference(h, engine="manifold")                                                # M5 to the table inserts
        t = trimesh.creation.cylinder(radius=1.7, height=40, sections=16); t.apply_translation([0, s*16.0, axis_h]); m = m.difference(t, engine="manifold")                            # M4 cap screws (tapped or nut)
    return m
def clip_cap(axis_h=32.0, w=50.0, l=30.0):
    ring = Polygon([(-18, 0), (18, 0), (18, 9), (-18, 9)]); m = ext(ring, l); V = m.vertices.copy(); m = trimesh.Trimesh(np.stack([V[:, 2]-l/2, V[:, 0], V[:, 1]+axis_h+4], 1), m.faces)
    cradle = trimesh.creation.cylinder(radius=TUBE_OD/2+0.25, height=l+4, sections=48); cradle.apply_transform(trimesh.transformations.rotation_matrix(math.pi/2, [0, 1, 0])); cradle.apply_translation([0, 0, axis_h])
    m = m.difference(cradle, engine="manifold")
    for s in (-1, 1):
        t = trimesh.creation.cylinder(radius=2.2, height=40, sections=16); t.apply_translation([0, s*16.0, axis_h]); m = m.difference(t, engine="manifold")
    return m
def pulley60():
    """GT2-like 60 tooth pulley (pitch 2 mm, pitch radius 19.1, tooth roots as 0.75 mm round grooves; teeth UNTESTED: try a printed 10 tooth strip with the belt first), 7 mm belt zone, 1 mm flanges r 21, 4 mm hub disc r 11 with 4 x M3 on a 16 mm circle for the servo horn (PLACEHOLDER pattern)"""
    ro = 18.85; pts = []
    teeth = unary_union([Point(0, 0).buffer(ro, 128)]+[])
    grooves = [Point((ro+0.05)*math.cos(2*math.pi*i/60), (ro+0.05)*math.sin(2*math.pi*i/60)).buffer(0.8, 24) for i in range(60)]
    disc = teeth.difference(unary_union(grooves)); m = ext(disc, 7.0, 4.0)
    parts = [m, ext(Point(0, 0).buffer(21.0, 96), 1.0, 3.0), ext(Point(0, 0).buffer(21.0, 96), 1.0, 11.0), ext(Point(0, 0).buffer(11.0, 64), 4.0, 0.0)]
    m = trimesh.util.concatenate(parts)
    m = trimesh.boolean.union(parts, engine="manifold")
    for a in range(4):
        h = trimesh.creation.cylinder(radius=1.6, height=40, sections=16); h.apply_translation([8*math.cos(math.pi/2*a), 8*math.sin(math.pi/2*a), 0]); m = m.difference(h, engine="manifold")
    c = trimesh.creation.cylinder(radius=4.5, height=40, sections=24); m = m.difference(c, engine="manifold")
    return m
def end_stop():
    m = trimesh.creation.box([30, 50, 34]); m.apply_translation([0, 0, 17])
    for s in (-1, 1):
        h = trimesh.creation.cylinder(radius=2.75, height=60, sections=24); h.apply_translation([0, s*19.0, 0]); m = m.difference(h, engine="manifold")
    t = trimesh.creation.cylinder(radius=11.9, height=34, sections=48); t.apply_transform(trimesh.transformations.rotation_matrix(math.pi/2, [0, 1, 0])); t.apply_translation([0, 0, 32]); m = m.difference(t, engine="manifold")
    pocket = trimesh.creation.box([8, 40, 14]); pocket.apply_translation([11, 0, 24]); m = m.difference(pocket, engine="manifold")                        # 8 mm slot for a rubber bumper
    return m
if __name__ == "__main__":
    out = pathlib.Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True); rec = {}
    for name, fn in (("truck", truck), ("tube_clip_base", clip_base), ("tube_clip_cap", clip_cap), ("pulley60_hub", pulley60), ("end_stop", end_stop)):
        m = fn(); m.export(out/f"{name}.stl"); ext_ = (m.bounds[1]-m.bounds[0]).tolist()
        rec[name] = dict(extent_mm=[round(e, 1) for e in ext_], watertight=bool(m.is_watertight), volume_cm3=round(float(m.volume)/1000, 2), fits={b: bool(max(ext_[:2]) <= max(d) and min(ext_[:2]) <= min(d)) for b, d in BEDS.items()})
    json.dump(rec, open(out/"parts_check_d.json", "w"), indent=1); print(json.dumps(rec, indent=1))
