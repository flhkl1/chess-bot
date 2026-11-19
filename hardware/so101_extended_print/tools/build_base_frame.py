"""Printed BASE CAPTURE FRAME for the follower (stability red team, finding 4; issues #61, #71).

Why: the stock Base_SO101 has NO mounting holes (its 5 x 8.7 mm diamonds are lightening vents), so the base cannot be bolted down through
its own slots.  The frame wraps the base's bottom outline with 0.3 mm clearance, presses the flange down with overlapping lips, and bolts to
the plywood plate through four lugs placed OUTSIDE the base outline (so nothing depends on measured slots).

Frame (STL frame of Individual/Base_SO101.stl: x across, z along (rear -16 .. front 71), y up; table plane y = 0):
  * pocket = exterior outline of the base (slices y = 3..16, union) offset by CLEAR = 0.3 mm; wall WALL = 5 mm; wall height 14 mm
    (the rotating shoulder bracket is 18.6 mm above the table, so the wall stays 4.6 mm below it)
  * LIPS only where the lip's inner edge is at least R_MIN = 54 mm from the pan axis (the bracket reaches r = 50.7 mm below z = 30 mm and 51.3 mm
    below z = 100 mm, the strut is far higher): 3 mm thick, 7 mm wide, underside 0.3 mm above the flange top (y = 17.5 + 0.3)
  * four boss/lugs (M5 clearance 5.5 mm, 10.5 mm counterbore for a washer + socket head, 5 mm floor), centres from BOLTS below
  * no wall inside the gap between the two arms of the base (that is where the pan servo and its horn stand)
Pan axis in the base STL frame: x = 0, z = 45.2 (the horn bosses of the STS3215 placed with the CAD joint origin fit circles at 45.19 +- 0.03 mm).
Print orientation: flipped (lips on the bed), tree supports under the bosses.  Needs no plane bigger than ~125 x 120 mm: fits the Prusa MK3S+ and the X1C.
Run with the Python 3.12 venv (trimesh numpy shapely manifold3d), submit through dibs.
"""
import json, os, pathlib, sys, numpy as np, trimesh
from shapely.geometry import Polygon, Point, box
from shapely.ops import unary_union
from shapely import affinity

ROOT = pathlib.Path(__file__).resolve().parents[1]
BASE = ROOT/"upstream/SO-ARM100/STL/SO101/Individual/Base_SO101.stl"
AXIS = np.array([0.0, 45.2])               # (x, z) of the pan axis in the base STL frame
CLEAR, WALL, H_WALL = 0.3, 5.0, 14.0
FLANGE_TOP = 17.5                           # y of the flat top of the base plate
LIP_T, LIP_W, LIP_GAP, R_MIN = 4.5, 7.0, 0.3, 54.0      # lip thickness 3 -> 4.5 mm (PR #119 hand check: bending stress ~ 1/t^2, envelope SF 1.05 -> 2.4; clearance to the bracket at r >= 54 mm is 75 mm)
BOSS_R, BOSS_H, HOLE_D, CBORE_D, FLOOR = 9.0, 14.0, 5.5, 10.5, 5.0
# design variants for the FE study (frame_fe.py): env FRAME_LIP_T, FRAME_FLOOR, FRAME_BOSS_R, FRAME_WALL, FRAME_LIP_W override the defaults above; FRAME_OUT picks the output folder
LIP_T = float(os.environ.get('FRAME_LIP_T', LIP_T)); FLOOR = float(os.environ.get('FRAME_FLOOR', FLOOR)); BOSS_R = float(os.environ.get('FRAME_BOSS_R', BOSS_R)); WALL = float(os.environ.get('FRAME_WALL', WALL)); LIP_W = float(os.environ.get('FRAME_LIP_W', LIP_W))
BOLTS = [(-35.0, -26.0), (35.0, -26.0), (-40.0, 76.0), (40.0, 76.0)]     # (x, z) in the base frame
HYBRID = bool(os.environ.get('FRAME_HYBRID'))       # hybrid: no printed lips; steel toe clamps (docs/ANTI_TIP.md) carry the uplift, the printed ring only locates the base
H_CL = FLANGE_TOP + LIP_GAP                          # clamp lug top = flange top + gap
CLAMP_LUGS = []                                      # (x, z, ux, uz): bolt position and the unit direction bolt -> clamp tip
if HYBRID:
    LIP_W = 0.0
    CLAMP_LUGS = [(-35.0, -26.0, 0.0, 1.0), (35.0, -26.0, 0.0, 1.0), (-64.0, 28.0, 1.0, 0.0), (64.0, 28.0, -1.0, 0.0)]
    BOLTS = [(x, z) for x, z, _, _ in CLAMP_LUGS] + [(-40.0, 76.0), (40.0, 76.0)]     # + the two front locating lugs (normal counterbore lugs)
TOWER = box(-24.5, -20.0, 24.5, 32.0)        # the vertical tower of the base stands here (x +-22.4, z -16 .. 30)


def base_outline(mesh):
    parts = []
    for y in (3.0, 6.0, 10.0, 13.0, 15.0, 16.0):
        s = mesh.section(plane_origin=[0, y, 0], plane_normal=[0, 1, 0])
        for e in s.discrete:
            p = Polygon(e[:, [0, 2]]).buffer(0)
            if p.area > 200: parts.append(Polygon(p.exterior))
    return unary_union(parts)


def prism(poly, z0, z1):
    """Extrude a shapely (multi)polygon from height z0 to z1; plan (x, z) -> mesh (x, y_plan, z_height) with the height on Z."""
    out = []
    for g in (poly.geoms if hasattr(poly, "geoms") else [poly]):
        if g.is_empty or g.area < 0.05: continue
        g = g.simplify(0.02).buffer(0)        # the sliced outline has near-duplicate vertices (1e-10 mm) that make the extrusion non-watertight
        if g.is_empty: continue
        m = trimesh.creation.extrude_polygon(g, z1 - z0); m.apply_translation([0, 0, z0]); out.append(m)
    return out


def union(ms): return trimesh.boolean.union(ms, engine="manifold") if len(ms) > 1 else ms[0]


def build():
    base = trimesh.load(BASE, force="mesh")
    O = base_outline(base)
    hull = O.convex_hull
    gap = (hull.difference(O)).buffer(0)
    big = max(gap.geoms, key=lambda g: g.area) if hasattr(gap, "geoms") else gap          # the U gap between the arms
    pocket = O.buffer(CLEAR, join_style=2)
    ring = O.buffer(CLEAR + WALL, join_style=2).difference(pocket).difference(big.buffer(CLEAR + WALL + 1.0))
    pan = Point(*AXIS)
    zone = pan.buffer(1e4).difference(pan.buffer(R_MIN)).difference(TOWER.buffer(2.0))    # r >= R_MIN and clear of the tower
    lip = pocket.difference(pocket.buffer(-LIP_W, join_style=2)).intersection(zone)
    tall = ring.intersection(lip.buffer(3.0)).buffer(0)
    boss_polys, holes = [], []
    for (bx, bz) in BOLTS:
        c = Point(bx, bz).buffer(BOSS_R, 48)
        near = ring.buffer(0.5).intersection(Point(bx, bz).buffer(BOSS_R + 14))
        boss_polys.append(unary_union([c, near]).convex_hull.difference(pocket))
        holes.append((bx, bz))
    clamp_polys = []
    for (bx, bz, ux, uz) in CLAMP_LUGS:                  # elongated clamp lug: 24 mm behind the bolt (heel), 8 mm toward the tip, 24 mm wide
        a = np.array([ux, uz]); nn = np.array([-uz, ux]); P0 = np.array([bx, bz])
        pts = [P0 - 24 * a - 12 * nn, P0 + 8 * a - 12 * nn, P0 + 8 * a + 12 * nn, P0 - 24 * a + 12 * nn]
        clamp_polys.append(Polygon(pts).union(Point(bx, bz).buffer(BOSS_R, 48)).difference(pocket))
    if HYBRID:
        boss_polys = boss_polys[len(CLAMP_LUGS):]        # the normal lugs only; the clamp lugs are built separately
    parts = prism(ring, 0, H_WALL) + prism(tall, 0, FLANGE_TOP + LIP_GAP + LIP_T) + prism(lip, FLANGE_TOP + LIP_GAP, FLANGE_TOP + LIP_GAP + LIP_T)
    parts += [m for p in boss_polys for m in prism(p, 0, BOSS_H)] + [m for p in clamp_polys for m in prism(p, 0, H_CL)]
    body = union(parts)
    cuts = []
    for (bx, bz) in holes:
        is_cl = HYBRID and any(abs(bx - c[0]) < 1e-6 and abs(bz - c[1]) < 1e-6 for c in CLAMP_LUGS)
        h = trimesh.creation.cylinder(radius=HOLE_D/2, height=(H_CL if is_cl else BOSS_H) + 2, sections=48); h.apply_translation([bx, bz, (H_CL if is_cl else BOSS_H)/2])
        if is_cl:
            cuts.append(h); continue
        cb = trimesh.creation.cylinder(radius=CBORE_D/2, height=BOSS_H - FLOOR + 1, sections=48); cb.apply_translation([bx, bz, FLOOR + (BOSS_H - FLOOR + 1)/2])
        cuts += [h, cb]
    body = trimesh.boolean.difference([body, union(cuts)], engine="manifold")
    return base, O, pocket, ring, lip, body


def bracket_profile():
    """min height of the pan-rotating bracket + strut above the table, per radius (1 mm bins), from the world-frame STL (body frame: table y = z + 2.4)."""
    m = trimesh.load(ROOT/"stl/springs/world/Rotation_Pitch_SO101_springpost_world.stl", force="mesh")
    P = trimesh.sample.sample_surface(m, 60000)[0]
    r = np.hypot(P[:, 0] - 38.8353, P[:, 1]); h = P[:, 2] + 2.4
    prof = np.full(200, 1e9)
    for ri, hi in zip(r.astype(int), h):
        if ri < 200 and hi < prof[ri]: prof[ri] = hi
    return prof


if __name__ == "__main__":
    out = pathlib.Path(os.environ["FRAME_OUT"]) if os.environ.get("FRAME_OUT") else ROOT/"stl/base_frame"; out.mkdir(exist_ok=True, parents=True)
    base, O, pocket, ring, lip, body = build()
    print("watertight", body.is_watertight, "volume cm3", round(body.volume/1000, 2), "mass PLA g (at 100% x 1.24)", round(body.volume*1.24e-3, 1))
    # frame in the service frame (x, z_plan -> Y, height -> Z): export; then the print orientation (flipped: lips on the bed)
    b = body.copy(); b.export(out/"Base_capture_frame_service.stl")
    pr = body.copy()
    if not HYBRID: pr.apply_transform(trimesh.transformations.rotation_matrix(np.pi, [1, 0, 0]))      # hybrid ring has no lips: prints in the service orientation (flat bottoms on the bed)
    pr.apply_translation(-pr.bounds[0]); pr.export(out/"Base_capture_frame.stl")
    print("service bounds", np.round(body.bounds, 1).tolist(), "extents (bed fit)", np.round(pr.extents, 1).tolist())
    # ---- checks ----
    # 1. no overlap with the base (clearance): sample the frame wall inner surface vs the base outline in plan
    inner = pocket.exterior.distance(O); print("plan clearance pocket - outline (mm):", round(inner, 2))
    # 2. lowest part of the rotating bracket + strut vs the frame at each radius
    prof = bracket_profile()
    V = body.vertices; rr = np.hypot(V[:, 0] - AXIS[0], V[:, 1] - AXIS[1]); hh = V[:, 2]
    worst = 1e9; wr = None
    for ri, hi in zip(rr, hh):
        c = prof[max(int(ri) - 1, 0):int(ri) + 2].min() - hi
        if c < worst: worst, wr = c, (round(ri, 1), round(hi, 1))
    print("min vertical clearance frame -> rotating bracket/strut (mm):", round(worst, 1), "at (r, h) =", wr)
    print("bracket min height at r<=50:", round(prof[:51].min(), 1), "; at r 51..95:", round(prof[51:96].min(), 1))
    # 3. lips: inner-edge radius and contact area on the flat top (inset 2.3 + 0.3 from the outline)
    if lip.is_empty: print("no lips (hybrid ring)"); sys.exit(0)
    print("lip plan area mm2", round(lip.area, 1), "inner-edge min r", round(min(pan_r for pan_r in [np.hypot(x - AXIS[0], z - AXIS[1]) for g in (lip.geoms if hasattr(lip, 'geoms') else [lip]) for x, z in g.exterior.coords]), 1))
    flat_top = O.buffer(-2.6)
    print("lip overlap on the flat top (mm2)", round(lip.intersection(flat_top).area, 1))
    # 4. lug geometry: M5 hole edge distance, bolt rectangle
    xs = [b[0] for b in BOLTS]; zs = [b[1] for b in BOLTS]
    print("bolt rectangle", max(xs) - min(xs), "x", max(zs) - min(zs), "mm; lever about the footprint centre z = 27.5:", round((max(zs) - min(zs))/2, 1))
    if not os.environ.get("FRAME_OUT"): json.dump({"pan_axis_stl_xz": AXIS.tolist(), "bolts_xz": BOLTS, "clear_mm": CLEAR, "wall_mm": WALL, "lip_mm": [LIP_T, LIP_W, LIP_GAP], "r_min_lip_mm": R_MIN},
              open(ROOT/"tools/base_frame_spec.json", "w"), indent=1)
