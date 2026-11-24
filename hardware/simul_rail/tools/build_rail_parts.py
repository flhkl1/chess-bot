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


def check(name, m, rec):
    ext = (m.bounds[1] - m.bounds[0]).tolist()
    rec[name] = dict(extent_mm=[round(e, 1) for e in ext], watertight=bool(m.is_watertight), volume_cm3=round(float(m.volume) / 1000, 2),
                     fits={b: bool(max(ext[:2]) <= max(d) and min(ext[:2]) <= min(d)) for b, d in BEDS.items()})


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--S", type=float, default=40.0); ap.add_argument("--Lb", type=float, default=160.0)
    a = ap.parse_args()
    parts = dict(carriage_plate_across=plate(a.S, a.Lb, 0, 0.0, rear=95.0, front=60.0), carriage_plate_along=plate(a.S, a.Lb, 90, 48.0, W=110.0, motor_side=-1), motor_mount=motor_mount(), belt_clamp=belt_clamp(), idler_bracket=idler_bracket(), endstop_flag=endstop_flag())
    rec = {}
    (OUT / "stl").mkdir(exist_ok=True)
    for k, m in parts.items():
        m.export(OUT / "stl" / f"{k}.stl")
        check(k, m, rec)
    rec["lug_clearance_mm"] = dict(across=round(lug_clearance(lug_positions(0, 0.0), a.S, a.Lb), 1), along_offset48=round(lug_clearance(lug_positions(90, 48.0), a.S, a.Lb), 1),
                                   along_offset0=round(lug_clearance(lug_positions(90, 0.0), a.S, a.Lb), 1))
    (OUT / "parts_check.json").write_text(json.dumps(rec, indent=1))
    print(json.dumps(rec, indent=1))
