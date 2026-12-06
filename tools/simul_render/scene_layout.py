"""Build the physical rig of any variant (R, B, B-) from hardware/simul_rail/layout_*.json (mm in the file, metres here).
World frame = the JSON frame: X along the tables, Y as in the file, Z from the floor; the arm faces as the file says.
Only parts that the JSON or docs/SIMUL_RAIL.md name are drawn. Parts the design does not specify in detail (motor
orientation on B, the chain's plan-view U, shelf angle, bracket) are drawn plain and listed in README_render.txt."""
import math
import bpy
from mathutils import Vector
import scene_static as S
from scene_static import box, cyl, mat, import_stl, curve_tube

mm = 0.001


def seg_pieces(a, b, joints):
    xs = [a] + [j for j in joints if a < j < b] + [b]
    return list(zip(xs[:-1], xs[1:]))


def strut(name, xc, y0, y1, z0, h, M, w=0.0413):
    """1-5/8 in half-slot strut channel along Y, slot up: web, two sides, two inward lips."""
    t = 0.0025
    m = M["steel"]
    box(name + "_web", (w, y1 - y0, t), (xc, (y0 + y1) / 2, z0 + t / 2), m, bevel=0.0006)
    for s_ in (-1, 1):
        box(f"{name}_s{s_}", (t, y1 - y0, h), (xc + s_ * (w - t) / 2, (y0 + y1) / 2, z0 + h / 2), m, bevel=0.0006)
        box(f"{name}_l{s_}", (0.0115, y1 - y0, t), (xc + s_ * (w / 2 - 0.0115 / 2), (y0 + y1) / 2, z0 + h - t / 2), m, bevel=0.0006)


def c_clamp(M, xc, y_edge, z_tab, side, idx, top):
    """4 in C-clamp. side=+1: edge at the low-y end of a table (table body at +y); -1: at the high-y end. Lower jaw under the
    table lip, screw pressing down on the strut top near its end."""
    s = side
    zlo = z_tab - 0.038 - 0.012
    zarm = top + 0.040
    ysp = y_edge - s * 0.034
    X = xc
    w = 0.016
    box(f"cl_sp{idx}_{side}_{y_edge:.2f}", (w, 0.010, zarm + 0.012 - zlo), (X, ysp, (zlo + zarm + 0.012) / 2), M["clamp"], bevel=0.003)
    box(f"cl_lo{idx}_{side}_{y_edge:.2f}", (w, 0.062, 0.012), (X, ysp + s * 0.026, zlo + 0.006), M["clamp"], bevel=0.002)
    box(f"cl_up{idx}_{side}_{y_edge:.2f}", (w, 0.062, 0.012), (X, ysp + s * 0.026, zarm + 0.006), M["clamp"], bevel=0.002)
    ys = y_edge + s * 0.012
    cyl(f"cl_scr{idx}_{side}_{y_edge:.2f}", 0.0055, zarm - top + 0.020, (X, ys, top + (zarm - top + 0.020) / 2), M["steel"], seg=16, bevel=0)
    cyl(f"cl_pad{idx}_{side}_{y_edge:.2f}", 0.011, 0.004, (X, ys, top + 0.002), M["steel"], seg=24, bevel=0)
    cyl(f"cl_han{idx}_{side}_{y_edge:.2f}", 0.0032, 0.085, (X, ys, zarm + 0.032), M["steel"], axis="X", seg=12, bevel=0)
    for e in (-1, 1):
        cyl(f"cl_kn{idx}_{side}_{y_edge:.2f}_{e}", 0.0065, 0.008, (X + e * 0.0425, ys, zarm + 0.032), M["steel"], seg=12, bevel=0)
    cyl(f"cl_plo{idx}_{side}_{y_edge:.2f}", 0.012, 0.004, (X, ys, z_tab - 0.038 - 0.002), M["rubber"], seg=24, bevel=0)


def clock_body(name, c, M):
    """DGT 1001 as a plain box with two button pads (drawn from the sim) and a display strip (the design says nothing about its styling)."""
    sx, sy, h = [v * mm for v in c["size_mm"]]
    cx, cy, z0 = c["x"] * mm, c["y"] * mm, c["z0"] * mm
    box(name + "_case", (sx, sy, h), (cx, cy, z0 + h / 2), M["pla_black"], bevel=0.004)
    disp = S.mat("clock_lcd", (0.55, 0.62, 0.50, 1), 0, 0.15, emit=(0.35, 0.45, 0.30, 1))
    box(name + "_lcd", (sx - 0.016, 0.060, 0.0006), (cx, cy, z0 + h + 0.0003), disp, bevel=0.0)
    for k, key in enumerate(("robot_button_xy", "opponent_button_xy")):
        bx, by = c[key]
        cyl(f"{name}_pad{k}", 0.011, 0.001, (bx * mm, by * mm, z0 + h - 0.0005), M["rubber"], seg=24, bevel=0)


def VAR_IS_R(J):
    return "trough" in J["drag_chain"]


def build_rig(J, M, stl_dir, variant):
    z_tab = J["heights_z"]["table_top"] * mm
    for t in J["tables"]:
        tb = S.folding_table(t["name"], t["x0"] * mm, t["y0"] * mm, M)
        tb.location = (0, 0, z_tab)
        # folding_table builds the long edge along X and the depth along Y from (x0, y0); here its D is the table depth (762)
    out = {}
    # cross-bars, feet, clamps
    for i, c in enumerate(J["cross_bars"]):
        xc = c["x_centre"] * mm
        hb = (c["z1"] - c["z0"]) * mm
        strut(f"xbar{i}", xc, c["y0"] * mm, c["y1"] * mm, z_tab, hb, M, w=c.get("width", 41.3) * mm)
        for k, lf in enumerate(c["levelling_feet"]):
            y = lf["y"] * mm
            cyl(f"pad{i}_{k}", 0.012, 0.004, (xc, y, z_tab + 0.002), M["rubber"], seg=24, bevel=0)
            cyl(f"jack{i}_{k}", 0.004, 0.008, (xc, y, z_tab + 0.008), M["steel"], seg=12, bevel=0)
        for k, cl in enumerate(c["clamps"]):
            c_clamp(M, xc, cl["y"] * mm, z_tab, 1 if cl["y"] < 100 else -1, i, top=c["z1"] * mm)
    # beam, rails
    bm = J["beam"]
    S.Z_BEAM0 = bm["z0"] * mm
    for i, (a, b) in enumerate(seg_pieces(bm["x0"], bm["x1"], bm["joints_x"])):
        S._beam(f"beam{i}", a * mm, b * mm, bm["y_centre"] * mm, M)
    rl = J["rails"]
    keys = ("joints_x_line_a", "joints_x_line_b")
    for li, yy in enumerate(rl["y"]):
        for i, (a, b) in enumerate(seg_pieces(rl["x0"], rl["x1"], rl[keys[li]] if len(rl["y"]) > 1 else rl[keys[0]])):
            box(f"rail{li}_{i}", ((b - a) * mm - 0.0004, 0.015, 0.010), ((a + b) / 2 * mm, yy * mm, (rl["z0"] + 5) * mm), M["rail_steel"], bevel=0.0004)
            for k in range(int((b - a) / 40)):
                cyl(f"rs{li}_{i}_{k}", 0.0028, 0.0012, ((a + 20 + k * 40) * mm, yy * mm, rl["z1"] * mm + 0.0003), M["steel"], seg=12, bevel=0)
    # belt on the beam between the rails, clamps at the ends, end switches
    cb = J["carriage"]
    yb = cb.get("belt_y", bm["y_centre"]) * mm
    zb = cb["belt_z"] * mm
    sw = J["end_switches"]
    bx0, bx1 = sw[0]["x"] * mm - 0.020, sw[1]["x"] * mm + 0.020
    box("belt_static", (bx1 - bx0, 0.0012, 0.006), ((bx0 + bx1) / 2, yb, zb), M["belt"], bevel=0)
    for k, x in enumerate((bx0, bx1)):
        import_stl(stl_dir / "belt_clamp.stl", f"belt_clamp{k}", M["pla_orange"], loc=(x - (0.015 if k == 0 else -0.015), yb - 0.007, zb - 0.004))
    for k, s_ in enumerate(sw):
        yv = s_["y"] * mm
        box(f"endsw{k}", (0.020, 0.010, 0.010), (s_["x"] * mm, yv - 0.005, bm["z1"] * mm - 0.012), M["pla_black"], bevel=0.0008)
        cyl(f"endroller{k}", 0.004, 0.004, (s_["x"] * mm, yv - 0.012, bm["z1"] * mm - 0.012), M["steel"], axis="Y", seg=16, bevel=0)
    # drag chain support and the chain's lanes (JSON drag_chain; R: off-table trough, B: vertical loop on a shelf)
    dc = J["drag_chain"]
    if VAR_IS_R(J):
        tr = dc["trough"]; zt = tr["z_top"] * mm
        x0, x1 = J["rails"]["x0"] * mm, J["rails"]["x1"] * mm
        yc_, wy = (tr["y"][0] + tr["y"][1]) / 2 * mm, (tr["y"][1] - tr["y"][0]) * mm
        box("trough_floor", (x1 - x0, wy, 0.004), ((x0 + x1) / 2, yc_, zt - 0.002), M["alu"], bevel=0.0005)
        box("trough_lip_out", (x1 - x0, 0.003, 0.012), ((x0 + x1) / 2, tr["y"][0] * mm + 0.0015, zt + 0.004), M["alu"], bevel=0.0004)
        for k, xb in enumerate((x0 + 0.35 * (x1 - x0), x0 + 0.65 * (x1 - x0))):          # two edge brackets clamped to the near table edge
            box(f"trbr_arm{k}", (0.030, 0.150, 0.006), (xb, -0.035, z_tab - 0.050), M["alu"], bevel=0.0008)
            box(f"trbr_up{k}", (0.030, 0.006, 0.050), (xb, tr["y"][0] * mm + 0.003, z_tab - 0.025), M["alu"], bevel=0.0008)
            box(f"trbr_in{k}", (0.030, 0.006, 0.040), (xb, 0.036, z_tab - 0.030), M["alu"], bevel=0.0008)
            cyl(f"trbr_scr{k}", 0.0045, 0.024, (xb, 0.0, z_tab - 0.050 + 0.0), M["steel"], seg=12, bevel=0)
        out["chain"] = dict(plane="xy", x_fix=dc["fixed_end_x"] * mm, length=2.3, lane_f=dc["lane_fixed"]["y_centre"] * mm, lane_m=dc["lane_moving"]["y_centre"] * mm,
                            other=zt + dc["chain_height_mm"] * mm / 2, thick=dc["lane_fixed"]["thickness_mm"] * mm, size_other=dc["chain_height_mm"] * mm)
    else:
        sh = dc["shelf"]; zt = sh["z_top"] * mm
        sx0, sx1 = J["beam"]["x0"] * mm + 0.05, J["beam"]["x1"] * mm - 0.05
        box("shelf_h", (sx1 - sx0, (sh["y"][1] - sh["y"][0]) * mm, 0.004), ((sx0 + sx1) / 2, (sh["y"][0] + sh["y"][1]) / 2 * mm, zt - 0.002), M["alu"], bevel=0.0005)
        box("shelf_v", (sx1 - sx0, 0.004, 0.040), ((sx0 + sx1) / 2, J["beam"]["y0"] * mm - 0.002, zt - 0.020), M["alu"], bevel=0.0005)
        zf = dc["lane_fixed_z"]; zm = dc["lane_moving_z"]
        out["chain"] = dict(plane="xz", x_fix=dc["fixed_end_x"] * mm, length=1.3, lane_f=(zf[0] + zf[1]) / 2 * mm, lane_m=(zm[0] + zm[1]) / 2 * mm,
                            other=(dc["chain_y"][0] + dc["chain_y"][1]) / 2 * mm, thick=(zf[1] - zf[0]) * mm, size_other=(dc["chain_y"][1] - dc["chain_y"][0]) * mm)
    # clocks (bodies)
    for c in J["clocks"]:
        clock_body(f"clock_{c['board']}", c, M)
    # sandbags (R only)
    if "sandbag" in str(J.get("ballast", "")):
        canvas = mat("canvas", (0.28, 0.30, 0.20, 1), 0, 0.9, bump=(300, 0.1))
        for k, t in enumerate(J["tables"]):
            xc = (t["x0"] + t["x1"]) / 2 * mm
            box(f"sandbag{k}", (0.45, 0.20, 0.09), (xc, 0.381, z_tab - 0.038 - 0.06), canvas, bevel=0.03)
            for sx in (-0.18, 0.18):
                box(f"strap{k}_{sx}", (0.03, 0.25, 0.006), (xc + sx, 0.381, z_tab - 0.038 - 0.06), M["rubber"], bevel=0.001)
    return out


def build_carriage(J, M, parent, stl_dir, variant):
    """Children of `parent` (an empty at the pan axis in plan, z = 0), coordinates in metres relative to the pan axis."""
    cb = J["carriage"]
    z1 = cb["plate_z"][1] * mm
    z0 = cb["plate_z"][0] * mm
    if variant == "R":
        yp = cb["pan_axis"][1] * mm
        S_plate = import_stl(stl_dir / "carriage_plate_across.stl", "plate", M["alu_dark"], loc=(0, 0, z1), parent=parent)
        blocks = [(b["dx"] * mm, b["y"] * mm - yp) for b in cb["blocks"]]
        mx, my = cb["motor"]["dx"] * mm, (cb["motor"]["y_range"][0] + cb["motor"]["y_range"][1]) / 2 * mm - yp
        shaft_dir = -1
    else:
        S_plate = import_stl(stl_dir / "carriage_plate_along.stl", "plate", M["alu_dark"], loc=(-cb["pan_axis_in_plate_x"] * mm, 0, z1), parent=parent)
        blocks = [(b["dx"] * mm, b["dy"] * mm) for b in cb["blocks"]]
        mx, my = cb["motor"]["dx"] * mm, 0.0
        shaft_dir = -1
    for k, (bx, by) in enumerate(blocks):
        box(f"blk{k}", (0.0588, 0.032, 0.0155), (bx, by, z0 - 0.008), M["block"], bevel=0.0012, parent=parent)
        for sy in (-1, 1):
            box(f"blkcap{k}_{sy}", (0.004, 0.030, 0.012), (bx + sy * 0.0314, by, z0 - 0.008), M["rubber"], bevel=0.0005, parent=parent)
        for a in (-1, 1):
            for b in (-1, 1):
                cyl(f"scr{k}_{a}{b}", 0.0028, 0.0025, (bx + a * 0.0125, by + b * 0.0125, z1 + 0.00125), M["steel"], seg=12, bevel=0.0003, parent=parent)
    # motor on the plate, printed mount, pulley
    import_stl(stl_dir / "motor_mount.stl", "motor_mount", M["pla_orange"], loc=(mx - 0.040, my - 0.023, z1), parent=parent)
    box("nema17", (0.042, 0.048, 0.042), (mx, my, z1 + 0.006 + 0.021), M["alu_dark"], bevel=0.0015, parent=parent)
    cyl("nema_boss", 0.011, 0.002, (mx, my + shaft_dir * 0.025, z1 + 0.027), M["alu"], axis="Y", seg=32, bevel=0, parent=parent)
    cyl("nema_shaft", 0.0025, 0.020, (mx, my + shaft_dir * 0.034, z1 + 0.027), M["steel"], axis="Y", seg=16, bevel=0, parent=parent)
    cyl("pulley20T", 0.0085, 0.012, (mx, my + shaft_dir * 0.036, z1 + 0.027), M["alu"], axis="Y", seg=40, bevel=0.0004, parent=parent)
    # belt: from the beam line up through the plate slots over the pulley
    sl = cb["belt_slots_dx"] if "belt_slots_dx" in cb else (cb["motor"]["dx"] - 30, cb["motor"]["dx"])
    zb = cb["belt_z"] * mm
    xa, xb = sl[0] * mm, sl[1] * mm
    ytop = z1 + 0.027 + 0.0085 + 0.0012
    pts = [(xa, 0, zb), (xa, 0, z1 + 0.002), (xa, 0, ytop), (xb, 0, ytop), (xb, 0, z1 + 0.002), (xb, 0, zb)]
    curve_tube("belt_over", pts, 0.0012, M["belt"], parent=parent)
    # end-stop flag on the plate's near edge at dx = 0
    ymin = -0.095 if variant == "R" else -0.080
    import_stl(stl_dir / "endstop_flag.stl", "endstop_flag", M["pla_orange"], loc=(-0.020, ymin - 0.001, z1), parent=parent)
    dc = J["drag_chain"]
    if VAR_IS_R(J):                                   # flat-bar bridge arm from the plate rear edge, over the clamps, down to the moving lane
        ym = dc["lane_moving"]["y_centre"] * mm - cb["pan_axis"][1] * mm
        ztop = z1 + 0.003
        zlane = dc["trough"]["z_top"] * mm + dc["chain_height_mm"] * mm
        box("bridge_h", (0.030, abs(ym - (-0.095)) + 0.030, 0.006), (0, (ym - 0.095) / 2 - 0.0, ztop), M["alu"], bevel=0.0007, parent=parent)
        box("bridge_v", (0.030, 0.006, ztop - zlane), (0, ym, (ztop + zlane) / 2), M["alu"], bevel=0.0007, parent=parent)
    else:                                             # bracket on the plate edge at seam-55, z about the plate
        box("chain_bracket", (0.030, 0.012, 0.040), (0, -0.055 - 0.006, z0 - 0.004), M["alu"], bevel=0.0007, parent=parent)
    return parent


# ---- animated drag chain ------------------------------------------------------------------------------------------------
class Chain:
    """U of links: plan view (R, lanes in y) or vertical loop (B, lanes in z). Bend radius = half the lane spacing.
    Schematic: the design fixes lanes, length and ends; link style is not specified (README_render.txt)."""
    PITCH = 0.0125

    def __init__(self, info, M):
        self.i = info
        self.n = int(info["length"] / self.PITCH)
        sz = (self.PITCH * 0.88, info["thick"], info["size_other"]) if info["plane"] == "xy" else (self.PITCH * 0.88, info["size_other"], info["thick"])
        self.objs = [box(f"chain{k}", sz, (0, 0, 0), M["chain"], bevel=0.0007) for k in range(self.n)]
        self.bridge_end = None

    def update(self, xc):
        i = self.i
        lf, lm = i["lane_f"], i["lane_m"]
        R = abs(lf - lm) / 2
        sgn = 1.0 if lm > lf else -1.0
        xf, L = i["x_fix"], i["length"]
        d = xc - xf
        s = 1.0 if d >= 0 else -1.0
        d = abs(d)
        at = min((d + math.pi * R - L) / 2, 0.0)
        len1 = -at
        for k, o in enumerate(self.objs):
            u = (k + 0.5) * self.PITCH
            if u <= len1:
                a, v, da, dv = -u, lf, -1.0, 0.0
            elif u <= len1 + math.pi * R:
                th = (u - len1) / R
                a, v = at - R * math.sin(th), lf + sgn * R * (1 - math.cos(th))
                da, dv = -math.cos(th), sgn * math.sin(th)
            else:
                a, v, da, dv = at + (u - len1 - math.pi * R), lm, 1.0, 0.0
            x = xf + s * a
            ang = math.atan2(dv, s * da)
            if i["plane"] == "xy":
                o.location = (x, v, i["other"]); o.rotation_euler = (0, 0, ang)
            else:
                o.location = (x, i["other"], v); o.rotation_euler = (0, -ang, 0)
