"""Redesign of the shoulder bracket strut and the upper-arm spring ear (#138 fix A cord link, #427 all 4 top horn screws, on-centre vs off-centre spring). NOT final: FE and the clearance check decide.
  Common: the spring base pin moves C_BACK = 10 mm farther back (cord link in series, Lp + c); the strut no longer covers the two rear horn screws (x = 34, y = +-5): its root is two cheeks at |y| in [8.5, 14.5]
          that grow out of the bracket body's rear face (x = 57-60, z 63-80) and run over the pan tab, so the screw columns |y| < 7.75 stay open from above (driver access through the slot).
  A (off-centre, the spring stays at y = -18.3 on the pin's outer end, the upper arm is NOT changed): cheeks only from the body to x = 18, then the solid 22 mm strut (y +-11) as today to the tip block,
          cantilever pin boss at y -11 .. -16 as today, hook at y = -18.3.
  B (on-centre): cheeks all the way to the tip (a 17 mm slot at y = 0 holds the 12 mm coil), clevis tip (two cheek blocks, M5 bolt through both, hook at y = 0 between them); the upper arm gets a clevis ear at y = 0
          whose cheeks (|y| 16.5-22.5) sit OUTSIDE the strut cheeks (new upper arm; the bolt is about 50 mm long, spacer washers keep the hook centred).
Outputs (world frame and print orientation, as build_spring_anchors.py): stl/redesign/{bracket_A,bracket_B,upper_arm_B}[_world].stl.   Needs trimesh numpy scipy shapely manifold3d.   python tools/build_bracket_redesign.py"""
import json, pathlib, sys, numpy as np, trimesh
ROOT = pathlib.Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT / "tools")); import orient, lengthen_link as L
F = json.load(open(ROOT / "tools/spring_frames.json"))
AXIS = np.array(F["lift_axis_world_mm"])
C_BACK = 10.0
HOOK_Z = AXIS[2] + 40.0
BASE_X = AXIS[0] - 110.0 - C_BACK                    # -50.8
ARM_HOOK = np.array([AXIS[0] - 25.0, AXIS[1], AXIS[2] + 58.0])
CHEEK_IN, CHEEK_OUT = 8.5, 14.5                      # cheek y range (outside the horn screw columns |y| = 5 +- 2.75)
CHEEK_H = 16.0                                       # cheek thickness in the arm plane
def box(x0, x1, y0, y1, z0, z1): return trimesh.creation.box(bounds=[[x0, y0, z0], [x1, y1, z1]])
def union(parts): return trimesh.boolean.union(parts, engine="manifold")
def hole_y(xc, zc, y0, y1, d=5.3):
    c = trimesh.creation.cylinder(radius=d / 2, height=y1 - y0, sections=48); c.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0])); c.apply_translation([xc, (y0 + y1) / 2, zc]); return c
def drill(m, xc, zc, y0, y1): return trimesh.boolean.difference([m, hole_y(xc, zc, y0, y1)], engine="manifold")
def beam(p0, p1, y0, y1, h, extra=8.0):
    """box of thickness h in the xz plane along p0 -> p1 (xz), extent y0..y1, extended by `extra` mm beyond both ends"""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float); d = p1 - p0; Ln = np.linalg.norm(d); dirv = d / Ln
    m = trimesh.creation.box(extents=[Ln + 2 * extra, y1 - y0, h]); T = np.eye(4)
    T[:3, :3] = np.column_stack([dirv, [0, 1, 0], np.cross([0, 1, 0], dirv)]); T[:3, 3] = [(p0[0] + p1[0]) / 2, (y0 + y1) / 2, (p0[2] + p1[2]) / 2]
    m.apply_transform(T); return m
def octagon_bar(xc, zc, y0, y1, af):
    from shapely.geometry import Polygon
    R = af / 2 / np.cos(np.pi / 8); ang = np.pi / 8 + np.arange(8) * np.pi / 4
    poly = Polygon([(xc + R * np.cos(a), zc + R * np.sin(a)) for a in ang]); m = trimesh.creation.extrude_polygon(poly, y1 - y0)
    return trimesh.Trimesh(m.vertices[:, [0, 2, 1]] + [0, y0, 0], m.faces[:, ::-1], process=True)
rp0 = trimesh.load(ROOT / "upstream/SO-ARM100/STL/SO101/Individual/Rotation_Pitch_SO101.stl", force="mesh"); rp0.apply_transform(np.array(F["rotation_pitch_local_to_world"]))
out = ROOT / "stl/redesign"; (out / "world").mkdir(parents=True, exist_ok=True)
def to_print(m):
    T = trimesh.transformations.rotation_matrix(np.radians(90), [1, 0, 0]); q = m.copy(); q.apply_transform(T); return orient.drop(q)      # pinned orientation of the kit: lift axis up
ROOT_PT = (58.0, 72.0)                                  # centre line of the cheeks at the body's rear face (x, z): cheek spans z 64..80 there
TIP_PT = (BASE_X, HOOK_Z - 6.0)
def cheeks(x_end_pt):
    parts = []
    for y0, y1 in ((-CHEEK_OUT, -CHEEK_IN), (CHEEK_IN, CHEEK_OUT)):
        parts.append(beam((ROOT_PT[0], 0, ROOT_PT[1]), (x_end_pt[0], 0, x_end_pt[1]), y0, y1, CHEEK_H, extra=4.0))
    return parts
# ---- bracket A -----------------------------------------------------------------------------------------------------------------------------
dirv = np.array([TIP_PT[0] - ROOT_PT[0], TIP_PT[1] - ROOT_PT[1]]); dirv /= np.linalg.norm(dirv)
t18 = (18.0 - ROOT_PT[0]) / dirv[0]; join = (ROOT_PT[0] + dirv[0] * t18, ROOT_PT[1] + dirv[1] * t18)       # centre line point at x = 18 where the solid beam starts
legsA = cheeks(join)
solidA = beam((join[0], 0, join[1]), (TIP_PT[0], 0, TIP_PT[1]), -11.0, 11.0, 14.0, extra=3.0)             # solid strut, 22 wide, 14 thick (as today)
bridge = box(join[0] - 4, join[0] + 8, -CHEEK_OUT, CHEEK_OUT, join[1] - 8, join[1] + 8)
tipA = box(BASE_X - 8, BASE_X + 8, -11.0, 11.0, HOOK_Z - 16, HOOK_Z + 8)
barA = octagon_bar(BASE_X, HOOK_Z, -16.0, -11.0, 11.0)                                                    # cantilever boss, hook at y = -18.3 beyond it (steel bolt)
brA = union([rp0] + legsA + [solidA, bridge, tipA, barA]); brA = drill(brA, BASE_X, HOOK_Z, -17.0, 11.1); assert brA.is_watertight
brA.export(out / "world/bracket_A_world.stl"); to_print(brA).export(out / "bracket_A.stl")
# ---- bracket B -----------------------------------------------------------------------------------------------------------------------------
legsB = cheeks(TIP_PT)
tipB = [box(BASE_X - 8, BASE_X + 8, y0, y1, HOOK_Z - 16, HOOK_Z + 8) for y0, y1 in ((-CHEEK_OUT, -CHEEK_IN), (CHEEK_IN, CHEEK_OUT))]
brB = union([rp0] + legsB + tipB); brB = drill(brB, BASE_X, HOOK_Z, -CHEEK_OUT - 0.1, CHEEK_OUT + 0.1); assert brB.is_watertight
brB.export(out / "world/bracket_B_world.stl"); to_print(brB).export(out / "bracket_B.stl")
# ---- upper arm B: stock link stretched as in build_spring_anchors.py, clevis ear at y = 0 ---------------------------------------------------
stock = trimesh.load(ROOT / "upstream/SO-ARM100/STL/SO101/Individual/Upper_arm_SO101.stl", force="mesh"); stock.apply_transform(np.array(F["upper_arm_stock_local_to_world"]))
cand = [c for c in L.candidates(stock, axis=2) if c[2] >= 2]; z0 = max(cand, key=lambda c: c[1])[0]
arm, z0 = L.lengthen(stock, z0, 140.0, axis=2); r = L.check(stock, arm, z0, 140.0, axis=2); assert r["ok"], r
xb, zh = ARM_HOOK[0], ARM_HOOK[2]
xb_ = {}
for yc in (-11.5, 11.5):
    hits = arm.ray.intersects_location([[xb + 40, yc, zh]], [[-1, 0, 0]])[0][:, 0]; xb_[yc] = hits.min() if len(hits) else None
x_back = max(v for v in xb_.values() if v is not None)
print("back face of the plate at the cheek y positions:", xb_)
EAR_IN, EAR_OUT = 16.5, 22.5                         # the arm's ear cheeks sit OUTSIDE the strut cheeks (|y| 8.5-14.5) so the two clear each other as the arm swings back (2 mm gap)
parts = []
for y0, y1 in ((-EAR_OUT, -EAR_IN), (EAR_IN, EAR_OUT)):
    ear = box(xb - 7.0, x_back + 3.0, y0, y1, zh - 9.0, zh + 9.0)
    xr = x_back + 2.0; xt = x_back - 8.0
    pts = np.array([[x, y, z] for x, hz in ((xr, 15.0), (xt, 9.0)) for y in (y0, y1) for z in (zh - hz, zh + hz)])
    parts += [ear, trimesh.convex.convex_hull(pts)]
armB = union([arm] + parts); armB = drill(armB, xb, zh, -EAR_OUT - 0.1, EAR_OUT + 0.1); assert armB.is_watertight
armB.export(out / "world/upper_arm_B_world.stl")
best = None
for rx in (90,):
    for ry in (90,):
        T = trimesh.transformations.concatenate_matrices(trimesh.transformations.rotation_matrix(np.radians(ry), [0, 1, 0]), trimesh.transformations.rotation_matrix(np.radians(rx), [1, 0, 0]))
        q = armB.copy(); q.apply_transform(T); q = orient.drop(q); best = q
best.export(out / "upper_arm_B.stl")
print(f"pin world A (-50.8, -18.3, {HOOK_Z:.1f}) / B (-50.8, 0, {HOOK_Z:.1f}); arm pin B ({xb:.1f}, 0, {zh:.1f}); x_back {x_back:.1f}")
for n, m in (("bracket_A", to_print(brA)), ("bracket_B", to_print(brB)), ("upper_arm_B", best)):
    print(f"{n}: watertight={m.is_watertight}, volume={m.volume/1000:.1f} cm3 (mass PLA 1.24 g/cm3 solid = {m.volume/1000*1.24:.0f} g, the kit uses about 25-45 % infill), extents={np.round(m.extents,1).tolist()}")
