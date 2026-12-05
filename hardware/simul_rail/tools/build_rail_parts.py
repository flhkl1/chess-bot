"""Printed and reference parts of the simul-rail carriage (docs/SIMUL_RAIL.md, issue #202). Same flow as hardware/so101_extended_print/tools: trimesh + shapely + manifold3d, STL out, bed check.
  python build_rail_parts.py [--S 60 --Lb 160]     -> ../stl/*.stl, ../parts_check.json
Parts:
  carriage_plate_6061.stl   REFERENCE ONLY (cut from 6 mm 6061 plate, not printed): four MGN15H block patterns (25 x 25 mm, M3) at (+-Lb/2, +-S/2); the base capture-frame's four M5 lugs
                            (hardware/so101_extended_print/tools/base_frame_spec.json: (+-35, -71.2) and (+-40, +30.8) mm from the pan axis) in TWO orientations (arm facing +y across the rails, or facing +x along them)
  motor_mount.stl           NEMA17 (31 mm bolt square, 22 mm pilot) plate with two slotted legs for belt tension; PLA
  belt_clamp.stl            two-piece GT2 6 mm belt clamp block (tooth-side pocket, M3 x 2); PLA
  idler_bracket.stl         GT2 20T idler (5 mm bore, M5 shaft) fork; PLA
  endstop_flag.stl          flag + KW12-3 microswitch bracket; PLA
All coordinates mm, X along the rail, Y across, Z up; the plate top is z = 0 for the plate part. Assumptions: 6 mm plate, S and Lb as given."""
import argparse
import json
from pathlib import Path

import numpy as np
import trimesh
from shapely.geometry import Point, box
from shapely.ops import unary_union

OUT = Path(__file__).resolve().parents[1]
BEDS = {"X1C": (256, 256), "MK3S+": (250, 210)}
PAN_FRAME_LUGS = [(-35.0, -71.2), (35.0, -71.2), (-40.0, 30.8), (40.0, 30.8)]        # (x across, z along) from the pan axis, base_frame_spec.json


def extrude(poly, h, z0=0.0):
    m = trimesh.creation.extrude_polygon(poly, h)
    m.apply_translation([0, 0, z0])
    return m


BLOCK_L, BLOCK_W = 58.8, 32.0        # MGN15H block length (along the rail) and width, mm (Hiwin catalog)
HEAD_R = 5.25                        # M5 counterbore / washer radius, mm


def lug_positions(orient, offset_x):
    """M5 lug centres in plate coordinates. orient 0: arm faces +y (across the rails); 90: arm faces along the rail. offset_x moves the pan axis along the rail."""
    c, s = np.cos(np.deg2rad(orient)), np.sin(np.deg2rad(orient))
    return [(c * x - s * z + offset_x, s * x + c * z) for x, z in PAN_FRAME_LUGS]


def lug_clearance(lugs, S, Lb):
    """Smallest distance (mm) from any M5 lug head circle to any block footprint (negative = the lug is under a block)."""
    worst = 1e9
    for sx in (-1, 1):
        for sy in (-1, 1):
            bx, by = sx * Lb / 2, sy * S / 2
            for lx, ly in lugs:
                dx = max(abs(lx - bx) - BLOCK_L / 2, 0.0); dy = max(abs(ly - by) - BLOCK_W / 2, 0.0)
                inside = abs(lx - bx) < BLOCK_L / 2 and abs(ly - by) < BLOCK_W / 2
                worst = min(worst, -1.0 if inside else float(np.hypot(dx, dy)) - HEAD_R)
    return worst


def plate(S, Lb, orient, offset_x, L=300.0, W=250.0, T=6.0, motor_side=1, rear=None, front=None):
    holes = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            cx, cy = sx * Lb / 2, sy * S / 2
            holes += [Point(cx + a * 12.5, cy + b * 12.5).buffer(1.7) for a in (-1, 1) for b in (-1, 1)]          # M3 clearance (3.4) on the 25 x 25 block pattern
    holes += [Point(x, y).buffer(2.75) for x, y in lug_positions(orient, offset_x)]                               # M5 clearance 5.5
    from shapely.geometry import box as _b
    for xs in (100.0, 130.0):                                                                                    # belt slots 14 x 8 mm at the drive end (motor module on the +x side, or the -x side for motor_side = -1)
        holes.append(_b(motor_side * xs - 7, -4, motor_side * xs + 7, 4))
    rear = W / 2 if rear is None else rear                                                                       # plate edge behind / ahead of the pan axis (y = 0 on the plate): asymmetric for the one-row build
    front = W / 2 if front is None else front
    shape = box(-L / 2, -rear, L / 2, front).difference(unary_union(holes))
    return extrude(shape, T, -T)


def motor_mount():
    """46 x 80 plate: NEMA17 pilot 22 mm + 4 x M3 on a 31 mm square at x = 23; two 14 mm tension slots (M4) at the flanges so the motor slides along x to tension the belt."""
    from shapely.geometry import LineString
    holes = [Point(23 + a * 15.5, 23 + b * 15.5).buffer(1.6) for a in (-1, 1) for b in (-1, 1)] + [Point(23, 23).buffer(11.0)]
    holes += [LineString([(50, y), (64, y)]).buffer(2.1) for y in (5.0, 41.0)]
    return extrude(box(0, 0, 80, 46).difference(unary_union(holes)), 6.0)


def belt_clamp():
    body = box(0, 0, 30, 14).difference(unary_union([Point(6, 7).buffer(1.6), Point(24, 7).buffer(1.6)]))
    m = extrude(body, 8.0)
    pocket = trimesh.creation.box([22, 6.6, 1.6]); pocket.apply_translation([15, 7, 8 - 0.8])
    return m.difference(pocket, engine="manifold")


def idler_bracket():
    base = box(0, 0, 30, 24).difference(unary_union([Point(8, 12).buffer(2.75), Point(22, 12).buffer(2.75)]))
    b = extrude(base, 4.0)
    ears = []
    for y in (2.0, 18.0):
        e = extrude(box(0, 0, 14, 4).difference(Point(7, 2).buffer(0.01)), 16.0)
        e = trimesh.creation.box([14, 4, 16]); e.apply_translation([15, y + 2, 4 + 8])
        ears.append(e)
    m = trimesh.util.concatenate([b] + ears)
    hole = trimesh.creation.cylinder(radius=2.6, height=30, sections=48); hole.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0])); hole.apply_translation([15, 12, 4 + 10])
    return m.difference(hole, engine="manifold")


def endstop_flag():
    base = box(0, 0, 40, 18).difference(unary_union([Point(8, 9).buffer(2.2), Point(32, 9).buffer(2.2)]))
    m = extrude(base, 4.0)
    sw = trimesh.creation.box([12, 20, 4]); sw.apply_translation([20, 9, 4 + 2])           # KW12-3 pocket stand-off (20 x 10.5 x 6.5 body, M2.5 x 2): modelled as a seat plate
    flag = trimesh.creation.box([3, 18, 24]); flag.apply_translation([38.5, 9, 12])
    return trimesh.util.concatenate([m, sw, flag])


# ------------------------------------------------------------------ option A (V-wheels on two 2040 V-slot beams, STS3215 belt drive); docs/SIMUL_RAIL_BUILD.md
SERVO_BODY = (45.4, 24.8)            # STS3215 footprint from the repo's SO-101 STL (third_party/vla-chess/assets/so101/assets/sts3215_03a_v1.stl: 45.4 x 24.8 x 39.6 incl. boss)


def servo_cradle():
    """52 x 32 x 21 block with a 45.8 x 25.2 pocket (16 deep) for the STS3215 body, shaft hole 12 mm at the pocket centre (PLACEHOLDER: the real boss is off-centre, measure the servo before printing),
    two 3 x 12 zip-tie slots through each long wall, four M3 holes at (+-18, +-8) from the centre to the carriage plate (flange 4 mm). Prints pocket up, no supports."""
    from shapely.geometry import box as _b
    base = extrude(_b(-30, -19, 30, 19).difference(unary_union([Point(x, y).buffer(1.7) for x in (-24, 24) for y in (-12, 12)] + [Point(0, 0).buffer(6.0)])), 4.0)
    walls = trimesh.creation.box([52.0, 32.0, 17.0]); walls.apply_translation([0, 0, 4 + 8.5])
    pocket = trimesh.creation.box([SERVO_BODY[0] + 0.4, SERVO_BODY[1] + 0.4, 17.0]); pocket.apply_translation([0, 0, 4 + 8.5 + 1.0])
    slots = []
    for y in (-14.5, 14.5):
        for x in (-12, 12):
            s = trimesh.creation.box([3.2, 6.0, 12.0]); s.apply_translation([x, y, 4 + 8.0]); slots.append(s)
    m = trimesh.util.concatenate([base, walls]).difference(pocket, engine="manifold")
    for s in slots: m = m.difference(s, engine="manifold")
    return m


def pulley_hub():
    """Adapter from the STS3215 horn to the 8 mm bore of a GT2 60T pulley: 22 mm disc x 4 with four M3 holes on a 16 mm circle (PLACEHOLDER pattern: measure the horn) and an 8.0 mm stub x 22 with a 0.6 mm
    D-flat for the pulley's grub screw. Prints disc down, stub up, no supports; 100 percent infill (belt tension 50 N at r 19 mm = 1 N.m on the stub)."""
    disc = trimesh.creation.cylinder(radius=11.0, height=4.0, sections=64); disc.apply_translation([0, 0, 2.0])
    stub = trimesh.creation.cylinder(radius=4.0, height=22.0, sections=48); stub.apply_translation([0, 0, 4 + 11.0])
    flat = trimesh.creation.box([2.0, 6.0, 14.0]); flat.apply_translation([4.0 + 1.0 - 0.6, 0, 4 + 15.0])
    m = trimesh.util.concatenate([disc, stub]).difference(flat, engine="manifold")
    for a in range(4):
        h = trimesh.creation.cylinder(radius=1.6, height=8.0, sections=24); h.apply_translation([8.0 * np.cos(np.pi / 2 * a), 8.0 * np.sin(np.pi / 2 * a), 2.0]); m = m.difference(h, engine="manifold")
    return m


def foot_ramp():
    """printed wedge over an L-bracket foot of option A: 20 wide, 24 long, 6 mm high at the leg, sloping to 0; the chain slides over it (18 pieces)"""
    from shapely.geometry import Polygon as _P
    tri = _P([(0, 0), (0, 6.0), (24.0, 0)])
    m = trimesh.creation.extrude_polygon(tri, 20.0)          # extrudes along z: (x, y) = (outwards, height)
    m.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0]))
    return m


def plate_wheel():
    """REFERENCE ONLY (cut from 6 mm 6061, not printed; 300 mm does not fit the beds): 300 x 140 plate of option A with 18 wheel-bolt holes (5.5 mm) at y = +-38, the four base lugs and the servo holes"""
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "manual")); import scene_wheel as SW
    return extrude(SW.plate_poly(), 6.0, -6.0)


def wheel_plate_check():
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "manual")); import scene_wheel as SW
    lugs = [(119.2, 35.0), (119.2, -35.0), (17.2, 40.0), (17.2, -40.0)]; holes = [(dx, sg * SW.WHEEL_Y) for dx in SW.WHEEL_DX for sg in (-1, 1)]
    pitch = min(b - a for a, b in zip(SW.WHEEL_DX, SW.WHEEL_DX[1:]))
    dmin = min(float(np.hypot(hx - lx, hy - ly)) for hx, hy in holes for lx, ly in lugs)
    return dict(wheel_pitch_min_mm=pitch, wheel_hole_to_lug_hole_min_mm=round(dmin, 1), wheel_dia_mm=24.0, wheels=len(holes), plate_mm=[300, 140, 6])


def check(name, m, rec):
    ext = (m.bounds[1] - m.bounds[0]).tolist()
    rec[name] = dict(extent_mm=[round(e, 1) for e in ext], watertight=bool(m.is_watertight), volume_cm3=round(float(m.volume) / 1000, 2),
                     fits={b: bool(max(ext[:2]) <= max(d) and min(ext[:2]) <= min(d)) for b, d in BEDS.items()})


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--S", type=float, default=40.0); ap.add_argument("--Lb", type=float, default=160.0)
    a = ap.parse_args()
    parts = dict(carriage_plate_across=plate(a.S, a.Lb, 0, 0.0, rear=95.0, front=60.0), carriage_plate_along=plate(a.S, a.Lb, 90, 48.0, W=110.0, motor_side=-1), motor_mount=motor_mount(), belt_clamp=belt_clamp(), idler_bracket=idler_bracket(), endstop_flag=endstop_flag(), servo_cradle=servo_cradle(), pulley_hub=pulley_hub(), carriage_plate_wheel=plate_wheel(), foot_ramp=foot_ramp())
    rec = {}
    (OUT / "stl").mkdir(exist_ok=True)
    for k, m in parts.items():
        m.export(OUT / "stl" / f"{k}.stl")
        check(k, m, rec)
    rec["lug_clearance_mm"] = dict(across=round(lug_clearance(lug_positions(0, 0.0), a.S, a.Lb), 1), along_offset48=round(lug_clearance(lug_positions(90, 48.0), a.S, a.Lb), 1),
                                   along_offset0=round(lug_clearance(lug_positions(90, 0.0), a.S, a.Lb), 1))
    rec["option_A_plate"] = wheel_plate_check()
    (OUT / "parts_check.json").write_text(json.dumps(rec, indent=1))
    print(json.dumps(rec, indent=1))
