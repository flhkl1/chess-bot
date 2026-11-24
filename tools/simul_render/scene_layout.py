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
    # drag-chain shelf (plain angle) along the beam's chain side, from the JSON
    dc = J["drag_chain"]
    cy0, cy1 = dc["chain_y"][0] * mm, dc["chain_y"][1] * mm
    side = -1 if cy1 * 1.0 <= bm["y0"] * mm + 1e-6 else 1                       # chain is on the low-y side of the beam
    sx0, sx1 = bm["x0"] * mm + 0.05, bm["x1"] * mm - 0.05
    yface = bm["y0"] * mm
    box("shelf_h", (sx1 - sx0, 0.060, 0.003), ((sx0 + sx1) / 2, yface - 0.030, dc["shelf_top_z"] * mm - 0.0015), M["alu"], bevel=0.0004)
    box("shelf_v", (sx1 - sx0, 0.003, 0.040), ((sx0 + sx1) / 2, yface - 0.0015, dc["shelf_top_z"] * mm - 0.020), M["alu"], bevel=0.0004)
    out["chain"] = dict(y_fixed=(cy0 + cy1) / 2, z0=dc["shelf_top_z"] * mm, h=(dc["chain_z"][1] - dc["chain_z"][0]) * mm, w=(cy1 - cy0) * mm / mm,
                        x_fix=dc["fixed_end_x"] * mm, length=2.3 if variant == "R" else 1.3)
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
    return parent


# ---- animated drag chain ------------------------------------------------------------------------------------------------
class Chain:
    """Plan-view U of links on the shelf. Fixed lane at y_fixed, moving lane `lane` further from the beam (bend radius lane/2).
    Schematic: the design fixes the chain's lane, length and ends but not the bend's plan geometry (README_render.txt)."""
    PITCH = 0.0125

    def __init__(self, info, M, y_move):
        self.i, self.y_move = info, y_move
        self.n = int(info["length"] / self.PITCH)
        self.objs = [box(f"chain{k}", (self.PITCH * 0.88, 0.024, info["h"]), (0, 0, 0), M["chain"], bevel=0.0007) for k in range(self.n)]

    def update(self, xc):
        i = self.i
        yf, ym = i["y_fixed"], self.y_move
        R = abs(yf - ym) / 2
        sgn = 1.0 if ym > yf else -1.0
        xf, L = i["x_fix"], i["length"]
        d = xc - xf
        s = 1.0 if d >= 0 else -1.0
        d = abs(d)
        at = min((d + math.pi * R - L) / 2, 0.0)             # tangent point along the travel axis (<= 0: behind the fixed end)
        z = i["z0"] + i["h"] / 2
        len1 = -at
        for k, o in enumerate(self.objs):
            u = (k + 0.5) * self.PITCH
            if u <= len1:
                a, y, da, dy = -u, yf, -1.0, 0.0
            elif u <= len1 + math.pi * R:
                th = (u - len1) / R
                a, y = at - R * math.sin(th), yf + sgn * R * (1 - math.cos(th))
                da, dy = -math.cos(th), sgn * math.sin(th)
            else:
                v = u - len1 - math.pi * R
                a, y, da, dy = at + v, ym, 1.0, 0.0
            o.location = (xf + s * a, y, z)
            o.rotation_euler = (0, 0, math.atan2(dy, s * da))
