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
    lean = "beams" in J
    for k, yb in enumerate([b["y_centre"] for b in J["beams"]] if lean else [J["beam"]["y_centre"]]):
        box(f"stringer{k}", (W - 2 * t - 0.04, t, h), (W / 2, yb * mm, za), wd, bevel=0.002)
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
    if lean:
        dark = S.mat("groove_dark", (0.02, 0.02, 0.02, 1), 0.2, 0.6)
        for bi, bmj in enumerate(J["beams"]):
            for i, (a_, b_) in enumerate(LY.seg_pieces(bmj["x0"], bmj["x1"], [bmj["x0"] + bmj["pieces_mm"][0], bmj["x0"] + bmj["pieces_mm"][0] + bmj["pieces_mm"][1]] if bi == 0 else [bmj["x0"] + 700, bmj["x0"] + 1700])):
                xc, L_ = (a_ + b_) / 2 * mm, (b_ - a_) * mm - 0.0006
                yc = bmj["y_centre"] * mm
                box(f"vbeam{bi}_{i}", (L_, 0.020, 0.040), (xc, yc, 0.757), M["alu"], bevel=0.0006)
                box(f"vgroove_top{bi}_{i}", (L_, 0.0075, 0.0012), (xc, yc, 0.7771), dark, bevel=0)
                inner = 1 if bi == 0 else -1                      # inner face points to the seam
                box(f"vgroove_in{bi}_{i}", (L_, 0.0012, 0.0075), (xc, yc + inner * 0.0101, 0.757), dark, bevel=0)
            for x in range(80, 2440, 150):                        # M5 bolt heads are below; a washer line shows where it is fastened (top of plywood, beside the beam)
                pass
        # belt in the gap at y = seam - 20, z = beam top - 8, anchored at the beam ends
        yb = J["beams"][0]["y_centre"] * mm
        yb = (J["beams"][0]["y_centre"] + J["beams"][1]["y_centre"]) / 2 * mm - 0.020
        zb = 0.777 - 0.008
        box("belt_static", ((J["beams"][0]["x1"] - J["beams"][0]["x0"]) * mm - 0.04, 0.0012, 0.006), (1.25, yb, zb), M["belt"], bevel=0)
        for k, x in enumerate((J["beams"][0]["x0"] * mm + 0.02, J["beams"][0]["x1"] * mm - 0.02)):
            import_stl(stl_dir / "belt_clamp.stl", f"belt_clamp{k}", M["pla_orange"], loc=(x - (0.015 if k == 0 else -0.015), yb - 0.007, zb - 0.004))
    else:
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


def vwheel(name, r, wd, loc, axis, M, parent):
    """V-groove wheel: two cones back to back (rim V), a bearing and a bolt head."""
    for sgn in (-1, 1):
        o = cyl(f"{name}_c{sgn}", r, wd / 2, loc, M["pla_black"], axis=axis, seg=40, bevel=0, parent=parent, r2=r * 0.78)
    cyl(f"{name}_hub", r * 0.45, wd + 0.004, loc, M["steel"], axis=axis, seg=24, bevel=0, parent=parent)


def build_carriage_lean(J, M, parent, stl_dir):
    """Lean carriage (children relative to the pan axis in plan, absolute z): 12 mm plywood plate, 8 top V-wheels, 4 hold-down wheels on
    flanges, the arm's STS3215 on the plate's -X end with a 60T GT2 pulley under the plate, idlers, belt, and the cable loop through the slot."""
    cb = J["carriage"]
    z0, z1 = cb["plate_z"][0] * mm, cb["plate_z"][1] * mm
    px = -cb["pan_axis_in_plate_x"] * mm
    ply = wood_mat("carriage_ply", (0.72, 0.55, 0.34), (0.86, 0.70, 0.48), scale=7, grain=2.5)
    box("plate", (0.300, 0.110, z1 - z0), (px, 0.0, (z0 + z1) / 2), ply, bevel=0.001, parent=parent)
    for k, w in enumerate(cb["wheels"]):
        r = w["dia_mm"] * mm / 2
        if w["kind"] == "top":
            vwheel(f"wt{k}", r, 0.010, (w["dx"] * mm, w["dy"] * mm, z0), "Y", M, parent)
        else:
            zc = (w["z_above_table_mm"] + J["table"]["top_z"]) * mm + 0.012
            box(f"fl{k}", (0.012, 0.040, z0 - zc + 0.004), (w["dx"] * mm, w["dy"] * mm * 0.0, (z0 + zc - 0.004) / 2), ply, bevel=0.0007, parent=parent) if k % 2 == 0 else None
            vwheel(f"wh{k}", r, 0.010, (w["dx"] * mm, w["dy"] * mm, zc), "Z", M, parent)
    # drive: STS3215 (45.2 x 24.7 x 35), shaft down through the plate, 60T pulley under the plate, 2 idlers on the plate, belt
    sx = -0.170
    servo = S.mat("sts", (0.04, 0.04, 0.045, 1), 0.2, 0.4, coat=0.2)
    box("sts3215", (0.0452, 0.0247, 0.035), (sx, 0.0, z1 + 0.0175), servo, bevel=0.0015, parent=parent)
    cyl("sts_horn", 0.010, 0.004, (sx, 0.0, z1 + 0.037), M["alu"], seg=32, bevel=0, parent=parent)
    yb = (J["beams"][0]["y_centre"] + J["beams"][1]["y_centre"]) / 2 * mm - 0.020 - J["beams"][0]["y_centre"] * mm - (J["beams"][1]["y_centre"] - J["beams"][0]["y_centre"]) * mm / 2 * mm / mm * 0.0
    ysm = -0.020                                              # belt lane: seam - 20 mm
    cyl("pulley60T", 0.0191, 0.010, (sx, ysm, 0.777 - 0.008), M["pla_orange"], seg=60, bevel=0.0003, parent=parent)
    cyl("pulley_shaft", 0.0025, z1 - (0.777 - 0.008) + 0.01, (sx, ysm, (z1 + 0.777 - 0.008) / 2), M["steel"], seg=12, bevel=0, parent=parent)
    for k, dx in enumerate((sx - 0.030, sx + 0.030)):
        cyl(f"idler{k}", 0.0055, 0.008, (dx, ysm + 0.0, 0.777 - 0.008), M["alu"], seg=24, bevel=0, parent=parent)
    # cable loop: the arm bus, camera USB and 12 V line go down through the 12 mm slot (y = seam + 22) and hang in a loop under the table
    sy = J["cable_chain"]["slot"]["y"] * mm - J["beams"][0]["y_centre"] * mm * 0.0 - 0.6096
    zt = J["table"]["top_z"] * mm
    pts = [(0.0, 0.0, z0 + 0.006), (0.0, sy, z0 - 0.002), (0.0, sy, zt - 0.02), (0.05, sy, zt - 0.20), (0.35, sy, zt - 0.32), (0.55, sy, zt - 0.22), (0.62, sy, zt - 0.04)]
    curve_tube("cable_loop", pts, 0.0045, M["cable"], parent=parent)
    curve_tube("cable_loop_red", [(p[0], p[1] + 0.006, p[2] - 0.004) for p in pts], 0.0018, M["cable_red"], parent=parent)
    return parent


_orig_build_carriage = build_carriage


def build_carriage(J, M, parent, stl_dir):
    if "wheels" in J["carriage"]:
        return build_carriage_lean(J, M, parent, stl_dir)
    return _orig_build_carriage(J, M, parent, stl_dir)
