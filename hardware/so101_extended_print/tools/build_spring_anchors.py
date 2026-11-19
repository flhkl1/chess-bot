"""Printable spring anchors for the long arm (stock +140 / +150 mm links), follower and leader.
Spec: arm agent (#31 / PR #52), validated in MuJoCo as a tendon. Hook points in the arm plane, relative to the shoulder_lift axis
(69.2, -18.3, 116.6) in the world frame of so101_ext125.xml / so101_ext140_150.xml (shoulder end identical):
    base hook   110 mm behind, 40 mm above the axis      -> world (-40.8, -18.3, 156.6), on the pan-rotating Rotation_Pitch bracket
    arm hook    58 mm along the link, 25 mm behind the plate centreline -> world (44.2, -18.3, 174.6)
The spring plane is y = -18.3, the middle of the -y rail, exactly as validated: pins stay inside the arm's width (no wider print).
Parts (no screws, no holes; both are parts rebuilt for the long arm anyway):
  * Rotation_Pitch_SO101_springpost.stl : stock shoulder bracket + strut from its rear flange to the base hook + pin
  * Upper_arm_SO101_plus140_spring.stl  : stock upper arm stretched +140 mm in its stock section + an ear on the back face of the -y rail + pin
Pins are regular-OCTAGON bars along y (issue #104; they were 12 mm diamonds whose 12 mm diagonal a 12 mm OD / 9.6 mm ID hook could not close around):
A/F 6.0 mm (corners 6.50 mm), a root collar (A/F 11, its outer face at y = -16.0) and a 2.5 mm flange (A/F 12) that keeps the hook on; the hook rides in the 4.0 mm gap between them. Octagon faces are never steeper than 45 degrees from the
bed in any of the 90-degree print orientations, so the pins print without supports, like the diamonds did. Numbers: tools/spring_hook_fit.py.
Run with the Python 3.12 venv (trimesh numpy scipy shapely manifold3d).  -> stl/springs/*.stl, stl/springs/world/*.stl, stl/long_arm/Upper_arm_SO101_plus140_spring.stl
"""
import json, pathlib, sys, numpy as np, trimesh
from shapely.geometry import Polygon
ROOT = pathlib.Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT/"tools")); import orient, lengthen_link as L
F = json.load(open(ROOT/"tools/spring_frames.json"))
AXIS = np.array(F["lift_axis_world_mm"])
BASE_HOOK = np.array([AXIS[0] - 110.0, AXIS[1], AXIS[2] + 40.0])     # (-40.8, -18.3, 156.6)
ARM_HOOK = np.array([AXIS[0] - 25.0, AXIS[1], AXIS[2] + 58.0])       # (44.2, -18.3, 174.6)
DELTA = 140.0                                                         # mm added to the upper arm (stock 142.2 -> 282.2); FINAL from the 57 mm study: upper +140, forearm +150
Y_PLANE = AXIS[1]                                     # spring plane, y = -18.3 (hook centre)
PIN_AF, COLLAR_AF, FLANGE_AF = 6.0, 11.0, 12.0        # octagon across-flats: pin, root collar, retaining flange (mm)
Y_COLLAR_OUT, FLANGE_T, HOOK_ZONE = -16.0, 2.5, 1.7   # collar outer face (a short lever for the hook); flange thickness; flange inner face HOOK_ZONE beyond the hook plane (hook + first coil are ~2.4 mm wide)
Y_FLANGE_IN = Y_PLANE - HOOK_ZONE                     # -21.3
Y_TIP = Y_FLANGE_IN - FLANGE_T                        # -23.8: flange outer face
def octagon_bar(xc, zc, y0, y1, af):                  # regular octagon, across-flats af, faces axis-aligned, along y; y0 < y1
    R = af / 2 / np.cos(np.pi / 8); ang = np.pi / 8 + np.arange(8) * np.pi / 4
    poly = Polygon([(xc + R * np.cos(a), zc + R * np.sin(a)) for a in ang])
    m = trimesh.creation.extrude_polygon(poly, y1 - y0)
    return trimesh.Trimesh(m.vertices[:, [0, 2, 1]] + [0, y0, 0], m.faces[:, ::-1], process=True)   # axes swapped (a reflection: flip winding)
def box(x0, x1, y0, y1, z0, z1): return trimesh.creation.box(bounds=[[x0, y0, z0], [x1, y1, z1]])
def pin(xc, zc, y_root):                              # root collar (y_root -> Y_COLLAR_OUT), pin, flange; the hook rides between collar and flange
    return trimesh.boolean.union([octagon_bar(xc, zc, Y_FLANGE_IN, y_root, PIN_AF), octagon_bar(xc, zc, Y_COLLAR_OUT, y_root, COLLAR_AF),
                                  octagon_bar(xc, zc, Y_TIP, Y_FLANGE_IN, FLANGE_AF)], engine="manifold")
def union(parts): return trimesh.boolean.union(parts, engine="manifold")
out = ROOT/"stl/springs"; (out/"world").mkdir(parents=True, exist_ok=True)
# ---- 1. shoulder bracket + strut + base pin ---------------------------------------------------------------------
rp = trimesh.load(ROOT/"upstream/SO-ARM100/STL/SO101/Individual/Rotation_Pitch_SO101.stl", force="mesh"); rp.apply_transform(np.array(F["rotation_pitch_local_to_world"]))
root = box(27.0, 37.0, -11.0, 11.0, 70.0, 84.0)                     # footprint on the rear flange top (z = 72.4); the pan-horn screw hole at x = 40 stays clear
tip = box(BASE_HOOK[0] - 8, BASE_HOOK[0] + 8, -11.0, 11.0, BASE_HOOK[2] - 16, BASE_HOOK[2] + 8)   # extends BELOW/behind the pin (the arm comes from above/in front)
p0 = np.array([32.0, 0.0, 76.0]); p1 = np.array([BASE_HOOK[0], 0.0, BASE_HOOK[2] - 6.0]); Ln = np.linalg.norm(p1 - p0); dirv = (p1 - p0) / Ln
Tm = np.eye(4); yv = np.array([0.0, 1.0, 0.0]); Tm[:3, :3] = np.column_stack([dirv, yv, np.cross(yv, dirv)]); Tm[:3, 3] = (p0 + p1) / 2
strut = trimesh.creation.box(extents=[Ln + 8.0, 22.0, 14.0]); strut.apply_transform(Tm)   # 14 mm thick in the arm plane, 22 mm wide along y
bar = pin(BASE_HOOK[0], BASE_HOOK[2], -11.0)
rp_post = union([rp, root, strut, tip, bar]); assert rp_post.is_watertight
rp_post.export(out/"world/Rotation_Pitch_SO101_springpost_world.stl")
trimesh.util.concatenate([root, strut, tip, bar]).export(out/"world/base_anchor_features_world.stl")
best = None   # lift-axis direction (world y) up or down, so the strut lies in the layer plane (bending stress along the layers)
for rx in (90,):                                    # PINNED to the orientation of the first release (lift axis up, pin tip down on the bed): the pin geometry of #104 made another
    for rz in (0,):                                 # candidate a hair better by the overhang rule, which would silently change the layer directions the structural FE assumed
        T = trimesh.transformations.concatenate_matrices(trimesh.transformations.rotation_matrix(np.radians(rz), [0, 0, 1]), trimesh.transformations.rotation_matrix(np.radians(rx), [1, 0, 0]))
        q = rp_post.copy(); q.apply_transform(T); q = orient.drop(q); key = (round(orient.overhang(q)), round(q.extents[2]))
        if best is None or key < best[0]: best = (key, q)
rp_print = best[1]; rp_print.export(out/"Rotation_Pitch_SO101_springpost.stl")
# ---- 2. upper arm: stock link in the world frame, stretched +150 mm along z in its stock section, plus ear and pin ----------
stock = trimesh.load(ROOT/"upstream/SO-ARM100/STL/SO101/Individual/Upper_arm_SO101.stl", force="mesh"); stock.apply_transform(np.array(F["upper_arm_stock_local_to_world"]))
cand = [c for c in L.candidates(stock, axis=2) if c[2] >= 2]
z0 = max(cand, key=lambda c: c[1])[0]                                 # strongest stable two-rail section (stock section)
arm, z0 = L.lengthen(stock, z0, DELTA, axis=2); r = L.check(stock, arm, z0, DELTA, axis=2); assert r["ok"], r
xb, zh = ARM_HOOK[0], ARM_HOOK[2]
x_back = arm.ray.intersects_location([[xb + 40, -18.3, zh]], [[-1, 0, 0]])[0][:, 0].min()          # back face of the -y rail at the hook height
y_out = arm.ray.intersects_location([[x_back + 6.0, -100, zh]], [[0, 1, 0]])[0][:, 1].min()        # outer -y face of that rail
ear = box(xb - 7.0, x_back + 3.0, -12.5, -6.5, zh - 9.0, zh + 9.0)                                 # on the back face, 3 mm embedded, at the inner part of the rail
apin = pin(xb, zh, -12.5)
# root gusset (structural agent, #53: sharp inside corner at the ear root): the ear widens in z from +-9 mm to +-15 mm over its last 10 mm before the rail face (a 6 x 10 mm chamfer-fillet),
# kept inside y = -12.5..-6.5 so it does not reach the hook zone
yg0, yg1 = -12.5, -6.5; xr = x_back + 2.0; xt = x_back - 8.0
pts = np.array([[x, y, z] for x, hz in ((xr, 15.0), (xt, 9.0)) for y in (yg0, yg1) for z in (zh - hz, zh + hz)])
gus = trimesh.convex.convex_hull(pts)
arm_sp = union([arm, ear, gus, apin]); assert arm_sp.is_watertight
arm_sp.export(out/"world/Upper_arm_SO101_plus140_spring_world.stl")
trimesh.util.concatenate([ear, gus, apin]).export(out/"world/arm_hook_posts_world.stl")
best = None
for rx in (90,):                                    # PINNED likewise (long axis along bed y, ear and pin horizontal); two orientations tie within 1 % of overhang after #104
    for ry in (90,):
        T = trimesh.transformations.concatenate_matrices(trimesh.transformations.rotation_matrix(np.radians(ry), [0, 1, 0]), trimesh.transformations.rotation_matrix(np.radians(rx), [1, 0, 0]))
        q = arm_sp.copy(); q.apply_transform(T); q = orient.drop(q)
        if q.extents[2] > 60: continue
        key = (round(orient.overhang(q)), round(q.extents[2]))
        if best is None or key < best[0]: best = (key, q)
arm_print = best[1]; arm_print.export(out/"Upper_arm_SO101_plus140_spring.stl"); (ROOT/"stl/long_arm").mkdir(exist_ok=True); arm_print.export(ROOT/"stl/long_arm/Upper_arm_SO101_plus140_spring.stl")
print(f"cut z0={z0:.1f} (world), stock-section area {max(c[1] for c in cand):.0f} mm2; arm back face x={x_back:.1f}, outer -y face y={y_out:.1f}")
print(f"base hook world {np.round(BASE_HOOK,1).tolist()}; arm hook world {np.round(ARM_HOOK,1).tolist()}")
for n, m in (("Rotation_Pitch_SO101_springpost", rp_print), ("Upper_arm_SO101_plus140_spring", arm_print)):
    print(f"{n}: watertight={m.is_watertight}, volume={m.volume/1000:.1f} cm3, extents={np.round(m.extents,1).tolist()}, overhang={orient.overhang(m):.0f} mm2")
