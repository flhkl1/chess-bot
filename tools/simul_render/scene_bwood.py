"""B-wood rig from hardware/simul_rail/layout_Bwood.json: a plywood-top 2x4 table, one 4080 beam screwed through the top, two MGN15
rails, the along-plate carriage (no V-wheels: the design rejected them), DGT 3000 clocks, an underslung cable-chain slot (schematic),
and 8 different boards. Parts the JSON does not detail (frame joinery, rubber feet, the chain's links) are drawn plain."""
import math
import bpy
import scene_static as S
from scene_static import box, cyl, mat, import_stl, curve_tube
import scene_layout as LY

mm = 0.001


def wood_mat(name, c1, c2, scale=18.0, rough=0.42, grain=3.0, seed=0.0):
    """Procedural wood: wavy bands between two colours, with a fine noise grain and gloss."""
    m = bpy.data.materials.get(name)
    if m:
        return m
    m = bpy.data.materials.new(name); m.use_nodes = True
    nt = m.node_tree
    b = nt.nodes["Principled BSDF"]
    tc = nt.nodes.new("ShaderNodeTexCoord"); mp = nt.nodes.new("ShaderNodeMapping")
    mp.inputs["Scale"].default_value = (1.0, 1.0 * grain, 1.0)
    wv = nt.nodes.new("ShaderNodeTexWave"); wv.wave_type = "BANDS"; wv.bands_direction = "Y"
    wv.inputs["Scale"].default_value = scale; wv.inputs["Distortion"].default_value = 6.0; wv.inputs["Detail"].default_value = 3.0
    nz = nt.nodes.new("ShaderNodeTexNoise"); nz.inputs["Scale"].default_value = 60.0; nz.inputs["Detail"].default_value = 6.0
    mix = nt.nodes.new("ShaderNodeMix"); mix.data_type = "FLOAT"; mix.inputs["Factor"].default_value = 0.25
    nt.links.new(wv.outputs["Fac"], mix.inputs["A"]); nt.links.new(nz.outputs["Fac"], mix.inputs["B"])
    ramp = nt.nodes.new("ShaderNodeValToRGB")
    ramp.color_ramp.elements[0].color = (*c1, 1); ramp.color_ramp.elements[1].color = (*c2, 1)
    nt.links.new(tc.outputs["Object"], mp.inputs["Vector"]); nt.links.new(mp.outputs["Vector"], wv.inputs["Vector"])
    nt.links.new(mp.outputs["Vector"], nz.inputs["Vector"])
    nt.links.new(mix.outputs["Result"], ramp.inputs["Fac"]); nt.links.new(ramp.outputs["Color"], b.inputs["Base Color"])
    bp = nt.nodes.new("ShaderNodeBump"); bp.inputs["Strength"].default_value = 0.08
    nt.links.new(nz.outputs["Fac"], bp.inputs["Height"]); nt.links.new(bp.outputs["Normal"], b.inputs["Normal"])
    b.inputs["Roughness"].default_value = rough
    b.inputs["Coat Weight"].default_value = 0.15
    return m


PAIRS = {"walnut / maple": ((0.17, 0.095, 0.05), (0.80, 0.62, 0.38)), "green / cream": ((0.12, 0.40, 0.22), (0.93, 0.89, 0.72)),
         "black / grey": ((0.035, 0.035, 0.04), (0.45, 0.45, 0.47)), "red / buff": ((0.55, 0.07, 0.05), (0.88, 0.76, 0.52)),
         "brown / tan": ((0.25, 0.13, 0.07), (0.74, 0.55, 0.33)), "blue / white": ((0.10, 0.22, 0.50), (0.93, 0.93, 0.95)),
         "dark / light": ((0.10, 0.075, 0.06), (0.78, 0.66, 0.48)), "black / white": ((0.03, 0.03, 0.035), (0.92, 0.92, 0.94))}


def board_bwood(sim, world, bd, name):
    """One board in its own size / border / thickness / kind / colours. Squares positions come from the planner export."""
    j = sim.j
    s, brd, th = j["square"], j["border"], j["board_thick"]
    cx, cy = j["board_center"]
    half = 4 * s + brd
    dark, light = PAIRS[bd["colour"]]
    kind = bd["kind"]
    z0 = 0.0                                                # sim z = 0 is the table top (the world empty sits at z = 737 mm)
    vinyl = "vinyl" in kind or "plastic" in kind
    if vinyl:
        edge = S.mat(f"{name}_edge", tuple(0.9 * c for c in dark) + (1,), 0.0, 0.7, bump=(200, 0.03))
    else:
        edge = wood_mat(f"{name}_edge", tuple(0.8 * c for c in dark), tuple(0.9 * c for c in dark), scale=14, grain=5)
    S.box(name + "_base", (2 * half, 2 * half, th), (cx, cy, z0 + th / 2), edge, bevel=min(0.0015, th * 0.4), parent=world)
    if vinyl:                                               # a slight curl at the corners of a roll-up board
        for sx in (-1, 1):
            for sy in (-1, 1):
                S.box(f"{name}_curl{sx}{sy}", (0.05, 0.05, 0.0012), (cx + sx * (half - 0.025), cy + sy * (half - 0.025), z0 + th + 0.0006), edge, bevel=0.0004, rot=(0.02 * sy, -0.02 * sx, 0), parent=world)
    lm = (wood_mat(f"{name}_l", tuple(0.9 * c for c in light), light, scale=10, grain=4) if not vinyl and "red" not in bd["colour"] else
          S.mat(f"{name}_l", light + (1,), 0.0, 0.5, bump=(600, 0.02)))
    dm = (wood_mat(f"{name}_d", dark, tuple(1.15 * c for c in dark), scale=10, grain=4) if not vinyl and "red" not in bd["colour"] else
          S.mat(f"{name}_d", dark + (1,), 0.0, 0.5, bump=(600, 0.02)))
    for nm, (x, y) in j["squares"].items():
        f, r = ord(nm[0]) - 97, int(nm[1]) - 1
        S.box(f"{name}_{nm}", (s - 0.0006, s - 0.0006, 0.0006), (x, y, z0 + th + 0.0003), lm if (f + r) % 2 else dm, bevel=0.0, parent=world)
    if bd.get("hinge_gap_mm"):                              # hinged folding board: the hinge line across the middle
        g = bd["hinge_gap_mm"] * mm
        if abs(j["board_yaw"] % 180) < 1e-3:                # board axes aligned with world x / y (yaw is a multiple of 90): hinge between ranks 4 and 5, across the board
            S.box(name + "_hinge", (2 * half, g, 0.0012), (cx, cy, z0 + th + 0.0006), S.mat("hinge", (0.05, 0.05, 0.05, 1), 0.2, 0.5), bevel=0, parent=world)
        else:
            S.box(name + "_hinge", (g, 2 * half, 0.0012), (cx, cy, z0 + th + 0.0006), S.mat("hinge", (0.05, 0.05, 0.05, 1), 0.2, 0.5), bevel=0, parent=world)
        for sgn in (-1, 1):
            S.box(f"{name}_hbrass{sgn}", (0.03, 0.006, 0.0015), (cx + sgn * (half - 0.02), cy, z0 + th + 0.0008), S.mat("brass2", (0.8, 0.55, 0.18, 1), 1.0, 0.3), bevel=0, parent=world)


def build_rig(J, M, stl_dir):
    zt = J["table"]["top_z"] * mm
    T = J["table"]
    ply = wood_mat("plywood", (0.78, 0.60, 0.38), (0.90, 0.74, 0.52), scale=6, grain=2.2, rough=0.5)
    ply_edge = wood_mat("plywood_edge", (0.55, 0.38, 0.20), (0.82, 0.66, 0.42), scale=60, grain=1.0, rough=0.55)
    W, D = (T["x1"] - T["x0"]) * mm, (T["y1"] - T["y0"]) * mm
    top_t = J["table"].get("top_thickness_mm", 18.0) * mm
    # top, with the 12 mm cable-chain slot along the beam (two strips + dark slot)
    sy = J["cable_chain"]["slot"]["y"] * mm; sw = J["cable_chain"]["slot"]["width"] * mm
    box("top_a", (W, sy - sw / 2, top_t), (W / 2, (sy - sw / 2) / 2, zt - top_t / 2), ply, bevel=0.0008)
    box("top_b", (W, D - sy - sw / 2, top_t), (W / 2, sy + sw / 2 + (D - sy - sw / 2) / 2, zt - top_t / 2), ply, bevel=0.0008)
    box("top_edge_front", (W, 0.002, top_t), (W / 2, -0.0005, zt - top_t / 2), ply_edge, bevel=0)
    box("slot_dark", (W, sw, 0.002), (W / 2, sy, zt - 0.014), S.mat("slot_dark", (0.01, 0.01, 0.01, 1), 0, 0.9), bevel=0)
    # 2x4 frame: members 38 x 89, on edge under the top (z 630-719); legs 718 long
    fm = J["frame_members_mm"]
    wd = wood_mat("pine", (0.62, 0.45, 0.25), (0.85, 0.68, 0.42), scale=8, grain=6, rough=0.6)
    za = zt - top_t - 0.089 / 2
    t, h = 0.038, 0.089
    box("apron_f", (W - 2 * t, t, h), (W / 2, t / 2 + 0.02, za), wd, bevel=0.002)
    box("apron_b", (W - 2 * t, t, h), (W / 2, D - t / 2 - 0.02, za), wd, bevel=0.002)
    for k, x in enumerate((t / 2 + 0.02, W - t / 2 - 0.02)):
        box(f"apron_s{k}", (t, D - 2 * t - 0.04, h), (x, D / 2, za), wd, bevel=0.002)
    box("stringer", (W - 2 * t - 0.04, t, h), (W / 2, J["beam"]["y_centre"] * mm, za), wd, bevel=0.002)
    ncr = fm.get("cross_rail_count", 3)
    for k, x in enumerate([W * (i + 1) / (ncr + 1) for i in range(ncr)]):
        box(f"cross{k}", (t, D - 2 * t - 0.04, h), (x, D / 2, za), wd, bevel=0.002)
    for kx, x in enumerate((0.02 + t, W - 0.02 - t)):
        for ky, y in enumerate((0.02 + t, D - 0.02 - t)):
            lz = fm["legs"][0] * mm
            box(f"leg{kx}{ky}", (h if False else 0.089, 0.038, lz), (x - (0.025 if kx == 0 else -0.025), y, zt - top_t - h - lz / 2 + h), wd, bevel=0.002)
            cyl(f"foot{kx}{ky}", 0.026, 0.014, (x - (0.025 if kx == 0 else -0.025), y, 0.007), M["rubber"], seg=24, bevel=0)
            # corner brace
            bx = x + (0.12 if kx == 0 else -0.12) - (0.025 if kx == 0 else -0.025)
            box(f"brace{kx}{ky}", (0.22, 0.026, 0.038), (bx, y, zt - top_t - 0.07), wd, bevel=0.001, rot=(0, (0.7 if kx == 0 else -0.7), 0))
    # beam screwed through the top, rails, bolts
    bm = J["beam"]
    S.Z_BEAM0 = bm["z0"] * mm
    for i, (a, b) in enumerate(LY.seg_pieces(bm["x0"], bm["x1"], [bm["x0"] + bm["pieces_mm"][0]])):
        S._beam(f"beam{i}", a * mm, b * mm, bm["y_centre"] * mm, M)
    for x in bm["bolts_x"]:                                  # bolt heads are below the top; the T-nut slots show on the beam's top face
        pass
    rl = J["rails"]
    for li, yy in enumerate(rl["y"]):
        for i, (a, b) in enumerate(LY.seg_pieces(rl["x0"], rl["x1"], rl["joints_x_line_a" if li == 0 else "joints_x_line_b"])):
            box(f"rail{li}_{i}", ((b - a) * mm - 0.0004, 0.015, 0.010), ((a + b) / 2 * mm, yy * mm, (rl["z0"] + 5) * mm), M["rail_steel"], bevel=0.0004)
            for k in range(int((b - a) / 40)):
                cyl(f"rs{li}_{i}_{k}", 0.0028, 0.0012, ((a + 20 + k * 40) * mm, yy * mm, rl["z1"] * mm + 0.0003), M["steel"], seg=12, bevel=0)
    # underslung chain below the top (schematic): a straight lane of links in the frame, plus the tow pin through the slot is drawn on the carriage
    zc = zt - top_t - 0.040
    for k in range(int(2.0 / 0.0125)):
        box(f"chain{k}", (0.011, 0.030, 0.015), (0.3 + k * 0.0125, sy, zc), M["chain"], bevel=0.0005)
    # clocks (DGT 3000, a plain box with button pads and a display strip)
    for c in J["clocks"]:
        LY.clock_body(f"clock_{c['board']}", c, M)
    return dict(sy=sy)


def build_carriage(J, M, parent, stl_dir):
    """Carriage children relative to the pan axis in plan (z absolute from the floor). Along plate, 4 blocks, NEMA17 at the -X end, tow pin."""
    cb = J["carriage"]
    z0, z1 = cb["plate_z"][0] * mm, cb["plate_z"][1] * mm
    import_stl(stl_dir / "carriage_plate_along.stl", "plate", M["alu_dark"], loc=(-cb["pan_axis_in_plate_x"] * mm, 0, z1), parent=parent)
    for k, b in enumerate(cb["blocks"]):
        bx, by = b["dx"] * mm, b["dy"] * mm
        box(f"blk{k}", (0.0588, 0.032, 0.0155), (bx, by, z0 - 0.008), M["block"], bevel=0.0012, parent=parent)
        for sy in (-1, 1):
            box(f"blkcap{k}_{sy}", (0.004, 0.030, 0.012), (bx + sy * 0.0314, by, z0 - 0.008), M["rubber"], bevel=0.0005, parent=parent)
        for a in (-1, 1):
            for bb in (-1, 1):
                cyl(f"scr{k}_{a}{bb}", 0.0028, 0.0025, (bx + a * 0.0125, by + bb * 0.0125, z1 + 0.00125), M["steel"], seg=12, bevel=0.0003, parent=parent)
    mx = -0.173
    import_stl(stl_dir / "motor_mount.stl", "motor_mount", M["pla_orange"], loc=(mx - 0.040, -0.023, z1), parent=parent)
    box("nema17", (0.042, 0.048, 0.042), (mx, 0.0, z1 + 0.006 + 0.021), M["alu_dark"], bevel=0.0015, parent=parent)
    cyl("nema_shaft", 0.0025, 0.020, (mx, -0.034, z1 + 0.027), M["steel"], axis="Y", seg=16, bevel=0, parent=parent)
    cyl("pulley20T", 0.0085, 0.012, (mx, -0.036, z1 + 0.027), M["alu"], axis="Y", seg=40, bevel=0.0004, parent=parent)
    # tow pin down through the 12 mm slot (y = seam + 48): a small bracket on the plate edge and a pin to the chain below the top
    sy = J["cable_chain"]["slot"]["y"] * mm - J["beam"]["y_centre"] * mm
    box("tow_bracket", (0.020, 0.012, 0.010), (0.0, 0.055 + 0.006, z1 - 0.003), M["alu"], bevel=0.0007, parent=parent)
    cyl("tow_pin", 0.0035, 0.095, (0.0, sy, J["table"]["top_z"] * mm - 0.04), M["steel"], seg=12, bevel=0, parent=parent)
    return parent
