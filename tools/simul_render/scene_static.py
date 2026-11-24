"""Static part of the simul-rail visualisation: tables, rail stack, carriage, drive, drag chain, clamps, floor, lights.
Run inside Blender (import from build_scene.py). Units: metres. Frame: X along the rail, Y across (towards the boards),
Z up with z = 0 at the TABLE TOP. Only parts named in docs/SIMUL_RAIL.md (branch simul-rail) are modelled.

Dimensions come from that document (section numbers in comments). Values the document does not fix are marked ASSUMED
and are listed in README_render.txt.
"""
import math
import bpy, bmesh
from mathutils import Vector, Matrix

# ---- dimensions (m) -------------------------------------------------------------------------------------------------
TABLE_L, TABLE_D, TABLE_H, TOP_T = 2.438, 0.762, 0.737, 0.030   # 8 ft x 30 in folding table (main's proposal; height ASSUMED 29 in)
FOOT_T, FOOT_ACROSS, FOOT_ALONG = 0.006, 0.200, 0.080           # sec 4.3: 6 mm plate 200 x 80 under the beam every 500 mm
BEAM_W, BEAM_H = 0.080, 0.040                                   # 4080 T-slot, 80 mm side down, 40 mm up
BAR_W, BAR_T = 0.100, 0.010                                     # 100 x 10 mm flat bar
RAIL_W, RAIL_H, RAIL_S = 0.015, 0.010, 0.060                    # MGN15, rails 60 mm apart (S)
BLOCK_L, BLOCK_W, BLOCK_H = 0.0588, 0.032, 0.016                # MGN15H (H = 16 mm from rail foot)
LB = 0.160                                                      # block spacing along the rail
PLATE_L, PLATE_W, PLATE_T = 0.300, 0.250, 0.006                 # carriage plate (across variant)
Z_BEAM0 = FOOT_T
Z_BAR0 = Z_BEAM0 + BEAM_H
Z_RAIL0 = Z_BAR0 + BAR_T
Z_PLATE0 = Z_RAIL0 + BLOCK_H - RAIL_H * 0 - 0.0              # block top sits BLOCK_H above the rail foot
Z_PLATE0 = Z_RAIL0 + BLOCK_H
Z_BASE = Z_PLATE0 + PLATE_T                                     # top of the carriage plate = the arm base plane


def mat(name, base=(0.8, 0.8, 0.8, 1), metal=0.0, rough=0.5, spec=0.5, coat=0.0, emit=None, bump=None, aniso=0.0, sss=0.0):
    m = bpy.data.materials.get(name)
    if m:
        return m
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    b = m.node_tree.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = base
    b.inputs["Metallic"].default_value = metal
    b.inputs["Roughness"].default_value = rough
    b.inputs["Coat Weight"].default_value = coat
    if aniso:
        b.inputs["Anisotropic"].default_value = aniso
    if sss:                                                     # faint subsurface sheen of printed plastic
        b.inputs["Subsurface Weight"].default_value = sss
        b.inputs["Subsurface Radius"].default_value = (0.6, 0.4, 0.3)
        b.inputs["Subsurface Scale"].default_value = 0.004
    if emit:
        b.inputs["Emission Color"].default_value = emit
        b.inputs["Emission Strength"].default_value = 3.0
    if bump:                                                    # fine layer lines / grain: noise bump
        n = m.node_tree.nodes.new("ShaderNodeTexNoise")
        n.inputs["Scale"].default_value = bump[0]
        n.inputs["Detail"].default_value = 8
        bp = m.node_tree.nodes.new("ShaderNodeBump")
        bp.inputs["Strength"].default_value = bump[1]
        m.node_tree.links.new(n.outputs["Fac"], bp.inputs["Height"])
        m.node_tree.links.new(bp.outputs["Normal"], b.inputs["Normal"])
    return m


def materials():
    M = {}
    M["alu"] = mat("alu", (0.78, 0.79, 0.81, 1), 1.0, 0.28, aniso=0.5)
    M["alu_dark"] = mat("alu_dark", (0.12, 0.12, 0.13, 1), 0.9, 0.35)           # black anodised plate / rails
    M["steel"] = mat("steel", (0.55, 0.56, 0.58, 1), 1.0, 0.22)
    M["rail_steel"] = mat("rail_steel", (0.62, 0.63, 0.65, 1), 1.0, 0.18)
    M["block"] = mat("block", (0.10, 0.10, 0.11, 1), 0.8, 0.3)
    M["pla_orange"] = mat("pla_orange", (0.92, 0.32, 0.04, 1), 0.0, 0.38, coat=0.15, bump=(900, 0.03))
    M["pla_white"] = mat("pla_white", (0.92, 0.92, 0.88, 1), 0.0, 0.42, coat=0.1, bump=(900, 0.03))
    M["pla_black"] = mat("pla_black", (0.03, 0.03, 0.035, 1), 0.0, 0.4, coat=0.1, bump=(900, 0.03))
    M["table_top"] = mat("table_top", (0.86, 0.85, 0.80, 1), 0.0, 0.55, bump=(400, 0.02))
    M["table_edge"] = mat("table_edge", (0.30, 0.30, 0.31, 1), 0.2, 0.6)
    M["table_leg"] = mat("table_leg", (0.17, 0.17, 0.18, 1), 0.7, 0.4)
    M["rubber"] = mat("rubber", (0.015, 0.015, 0.015, 1), 0.0, 0.8)
    M["clamp"] = mat("clamp", (0.05, 0.05, 0.055, 1), 0.6, 0.45, bump=(60, 0.05))
    M["clamp_pad"] = mat("clamp_pad", (0.6, 0.12, 0.05, 1), 0.0, 0.5)
    M["chain"] = mat("chain", (0.06, 0.06, 0.065, 1), 0.0, 0.45, coat=0.1)
    M["cable"] = mat("cable", (0.02, 0.02, 0.02, 1), 0.0, 0.5)
    M["cable_red"] = mat("cable_red", (0.6, 0.04, 0.03, 1), 0.0, 0.5)
    M["belt"] = mat("belt", (0.015, 0.015, 0.016, 1), 0.0, 0.7)
    M["brass"] = mat("brass", (0.8, 0.55, 0.18, 1), 1.0, 0.3)
    M["pcb"] = mat("pcb", (0.02, 0.18, 0.1, 1), 0.2, 0.4)
    M["floor"] = mat("floor", (0.045, 0.047, 0.05, 1), 0.0, 0.32, bump=(30, 0.02))
    return M


def _link(o, coll=None):
    (coll or bpy.context.scene.collection).objects.link(o)
    return o


def box(name, size, loc, m, bevel=0.0007, rot=(0, 0, 0), parent=None, coll=None):
    """size = full (x, y, z); loc = centre."""
    me = bpy.data.meshes.new(name)
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    for v in bm.verts:
        v.co.x *= size[0]; v.co.y *= size[1]; v.co.z *= size[2]
    bm.to_mesh(me); bm.free()
    o = bpy.data.objects.new(name, me)
    o.location = loc; o.rotation_euler = rot
    o.data.materials.append(m)
    if bevel:
        bv = o.modifiers.new("bv", "BEVEL"); bv.width = bevel; bv.segments = 2; bv.limit_method = "ANGLE"
    for p in o.data.polygons:
        p.use_smooth = False
    if parent:
        o.parent = parent
    return _link(o, coll)


def cyl(name, r, h, loc, m, axis="Z", seg=48, bevel=0.0004, parent=None, coll=None, r2=None):
    me = bpy.data.meshes.new(name)
    bm = bmesh.new()
    bmesh.ops.create_cone(bm, cap_ends=True, segments=seg, radius1=r, radius2=(r if r2 is None else r2), depth=h)
    bm.to_mesh(me); bm.free()
    o = bpy.data.objects.new(name, me)
    o.location = loc
    if axis == "X":
        o.rotation_euler = (0, math.pi / 2, 0)
    elif axis == "Y":
        o.rotation_euler = (math.pi / 2, 0, 0)
    o.data.materials.append(m)
    for p in o.data.polygons:
        p.use_smooth = True
    if bevel:
        bv = o.modifiers.new("bv", "BEVEL"); bv.width = bevel; bv.segments = 2; bv.limit_method = "ANGLE"
    if parent:
        o.parent = parent
    return _link(o, coll)


def curve_tube(name, pts, r, m, closed=False, bevel_res=4, coll=None, parent=None):
    cu = bpy.data.curves.new(name, "CURVE")
    cu.dimensions = "3D"; cu.bevel_depth = r; cu.bevel_resolution = bevel_res; cu.use_fill_caps = True
    sp = cu.splines.new("POLY"); sp.points.add(len(pts) - 1)
    for p, c in zip(sp.points, pts):
        p.co = (c[0], c[1], c[2], 1)
    sp.use_cyclic_u = closed
    o = bpy.data.objects.new(name, cu)
    o.data.materials.append(m)
    if parent:
        o.parent = parent
    return _link(o, coll)


def import_stl(path, name, m, loc=(0, 0, 0), rot=(0, 0, 0), scale=0.001, parent=None):
    bpy.ops.wm.stl_import(filepath=str(path))
    o = bpy.context.selected_objects[0]
    o.name = name
    o.scale = (scale,) * 3
    o.rotation_euler = rot
    o.location = loc
    o.data.materials.clear(); o.data.materials.append(m)
    bpy.ops.object.shade_smooth_by_angle(angle=math.radians(35))
    if parent:
        o.parent = parent
    return o


# ---- tables ---------------------------------------------------------------------------------------------------------
def folding_table(name, x0, y0, M):
    """One 8 ft x 30 in folding table, its top spanning x0..x0+L, y0..y0+D at z = 0 (top surface). Two leg frames (open)."""
    L, D, H, T = TABLE_L, TABLE_D, TABLE_H, TOP_T
    root = bpy.data.objects.new(name, None); _link(root)
    top = box(name + "_top", (L, D, T), (x0 + L / 2, y0 + D / 2, -T / 2), M["table_top"], bevel=0.006, parent=root)
    # rolled steel lip around the top, and the underside frame
    for s, (sx, sy, cx, cy) in enumerate(((L, 0.012, 0, -D / 2 + 0.006), (L, 0.012, 0, D / 2 - 0.006))):
        box(f"{name}_lip{s}", (sx, sy, T + 0.004), (x0 + L / 2 + cx, y0 + D / 2 + cy, -T / 2 - 0.002), M["table_edge"], bevel=0.003, parent=root)
    for s in (-1, 1):
        box(f"{name}_lipe{s}", (0.012, D, T + 0.004), (x0 + L / 2 + s * (L / 2 - 0.006), y0 + D / 2, -T / 2 - 0.002), M["table_edge"], bevel=0.003, parent=root)
    ztop = -T
    for s, xl in enumerate((x0 + 0.30, x0 + L - 0.30)):          # leg frames: two tube legs each + cross rail + brace
        for sy in (-1, 1):
            cyl(f"{name}_leg{s}{sy}", 0.0125, H - T - 0.01, (xl, y0 + D / 2 + sy * (D / 2 - 0.05), ztop - (H - T - 0.01) / 2), M["table_leg"], parent=root)
            cyl(f"{name}_foot{s}{sy}", 0.016, 0.012, (xl, y0 + D / 2 + sy * (D / 2 - 0.05), ztop - (H - T) + 0.004), M["rubber"], parent=root)
        box(f"{name}_xrail{s}", (0.03, D - 0.10, 0.03), (xl, y0 + D / 2, ztop - 0.035), M["table_leg"], bevel=0.003, parent=root)
        cyl(f"{name}_axle{s}", 0.01, D - 0.1, (xl, y0 + D / 2, ztop - (H - T) * 0.62), M["table_leg"], axis="Y", parent=root)
    for sy in (-1, 1):
        box(f"{name}_brace{sy}", (L - 0.6, 0.02, 0.02), (x0 + L / 2, y0 + D / 2 + sy * (D / 2 - 0.05), ztop - 0.12), M["table_leg"], bevel=0.003, parent=root)
    return root


# ---- rail stack -----------------------------------------------------------------------------------------------------
def rail_stack(M, x_min, x_max, y_c, foot_pitch=0.5, stl_dir=None, rail_len_piece=1.5):
    """Foot plates, 4080 beam, flat bar, twin MGN15 rails with end stops, belt, belt clamps at the beam ends. Returns the
    list of foot plate x centres. Beam is built from pieces <= 1.5 m with visible joints and a splice plate at each."""
    L = x_max - x_min
    xs = []
    n = int(round(L / foot_pitch)) + 1
    for i in range(n):
        xs.append(x_min + 0.04 + i * (L - 0.08) / (n - 1))
    for i, x in enumerate(xs):                                   # foot plates + M8 levelling feet (jack screws)
        box(f"foot{i}", (FOOT_ALONG, FOOT_ACROSS, FOOT_T), (x, y_c, FOOT_T / 2), M["alu"], bevel=0.0012)
        for sx in (-1, 1):
            for sy in (-1, 1):
                cyl(f"jack{i}{sx}{sy}", 0.004, 0.012, (x + sx * 0.028, y_c + sy * 0.082, FOOT_T + 0.002), M["steel"], seg=16)
    # beam in pieces, flat bar in 1 m pieces (staggered), rails in 1.5 m pieces (staggered)
    def pieces(total, plen, off=0.0):
        a, out = off, []
        out.append((x_min, x_min + (plen - 0)) if off == 0 else (x_min, x_min + off))
        a = out[0][1]
        while a < x_max - 1e-6:
            b = min(a + plen, x_max)
            out.append((a, b)); a = b
        return out
    for i, (a, b) in enumerate(pieces(L, rail_len_piece)):
        a, b = max(a, x_min), min(b, x_max)
        if b - a < 0.01: continue
        _beam(f"beam{i}", a, b, y_c, M)
        if a > x_min + 1e-3:                                      # splice plate under the beam joint (sec 4.3)
            box(f"splice{i}", (0.100, BEAM_W - 0.006, 0.006), (a, y_c, Z_BEAM0 - 0.003 + 0.0), M["alu"], bevel=0.001)
    for i, (a, b) in enumerate(pieces(L, 1.0, off=0.4)):
        a, b = max(a, x_min), min(b, x_max)
        if b - a < 0.01: continue
        box(f"bar{i}", (b - a - 0.0006, BAR_W, BAR_T), ((a + b) / 2, y_c, Z_BAR0 + BAR_T / 2), M["alu"], bevel=0.0006)
    for sy in (-1, 1):
        for i, (a, b) in enumerate(pieces(L, rail_len_piece, off=0.9)):
            a, b = max(a, x_min), min(b, x_max)
            if b - a < 0.01: continue
            yy = y_c + sy * RAIL_S / 2
            box(f"rail{sy}_{i}", (b - a - 0.0004, RAIL_W, RAIL_H), ((a + b) / 2, yy, Z_RAIL0 + RAIL_H / 2), M["rail_steel"], bevel=0.0004)
            for k in range(int((b - a) / 0.04)):                   # rail screws, pitch 40 mm
                cyl(f"rs{sy}{i}{k}", 0.0028, 0.0012, (a + 0.02 + k * 0.04, yy, Z_RAIL0 + RAIL_H + 0.0003), M["steel"], seg=12, bevel=0)
    return xs


def _beam(name, a, b, y_c, M):
    """4080 T-slot piece a..b (X): built from slabs that leave the 8 mm top slots open (decorative; no section data in the
    design doc, see sec 4.3 where the seller's section data is flagged as unchecked)."""
    root = bpy.data.objects.new(name, None); _link(root); root.location = ((a + b) / 2, y_c, Z_BEAM0)
    Lx, w, h, sl, d = b - a, BEAM_W, BEAM_H, 0.008, 0.012
    segs = [(-w / 2, -0.020 - sl / 2), (-0.020 + sl / 2, 0.020 - sl / 2), (0.020 + sl / 2, w / 2)]
    for i, (y0, y1) in enumerate(segs):
        box(f"{name}_t{i}", (Lx, y1 - y0, d), (0, (y0 + y1) / 2, h - d / 2), M["alu"], bevel=0.0006, parent=root)
    box(f"{name}_core", (Lx, w, h - 2 * d), (0, 0, h / 2), M["alu"], bevel=0.0006, parent=root)
    box(f"{name}_bot", (Lx, w, d), (0, 0, d / 2), M["alu"], bevel=0.0006, parent=root)
    return root


# ---- carriage, drive --------------------------------------------------------------------------------------------------
def carriage(M, parent, stl_dir):
    """Carriage group under `parent` (an empty that is animated along the rail; its origin is the pan axis on the
    plate, z = 0 at the table top). Plate, four MGN15H blocks, the printed drive parts of docs/SIMUL_RAIL.md sec 9."""
    P = parent
    box("plate", (PLATE_L, PLATE_W, PLATE_T), (0, 0, Z_PLATE0 + PLATE_T / 2), M["alu_dark"], bevel=0.0012, parent=P)
    for sx in (-1, 1):
        for sy in (-1, 1):
            bx, by = sx * LB / 2, sy * RAIL_S / 2
            box(f"blk{sx}{sy}", (BLOCK_L, BLOCK_W, BLOCK_H - RAIL_H * 0 - 0.001), (bx, by, Z_RAIL0 + (BLOCK_H - 0.001) / 2 + 0.0005), M["block"], bevel=0.001, parent=P)
            box(f"blkcap{sx}{sy}", (0.004, BLOCK_W - 0.002, BLOCK_H - 0.004), (bx + 0.0294 * 1, by, Z_RAIL0 + 0.008), M["rubber"], bevel=0.0005, parent=P) if sx > 0 else None
            for a in (-1, 1):
                for b in (-1, 1):                              # M3 screws (25 x 25 mm pattern)
                    cyl(f"scr{sx}{sy}{a}{b}", 0.0028, 0.0025, (bx + a * 0.0125, by + b * 0.0125, Z_PLATE0 + PLATE_T + 0.00125), M["steel"], seg=12, bevel=0.0003, parent=P)
    return P


def printed_parts(M, parent, stl_dir):
    """Printed parts from hardware/simul_rail/stl on the carriage, placed by their names' purpose only."""
    out = {}
    out["motor_mount"] = import_stl(stl_dir / "motor_mount.stl", "motor_mount", M["pla_orange"], loc=(0.0, 0.0, 0.0), parent=parent)
    return out
