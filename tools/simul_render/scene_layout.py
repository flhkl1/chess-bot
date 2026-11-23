"""Build the physical rig from hardware/simul_rail/layout_one_row_two_tables.json (mm in the file; metres here).
World frame = the file's frame: X along the joined tables from the left end, Y from the near table edge (the carriage
side), Z up from the FLOOR; the arm faces +Y. Only parts that file or docs/SIMUL_RAIL.md names are drawn; the shelf
angle and the chain bracket are drawn plain, as the simul-rail agent said (not in the BOM).
"""
import math
from pathlib import Path
import bpy
from mathutils import Vector
import scene_static as S
from scene_static import box, cyl, mat, import_stl, curve_tube

mm = 0.001


def seg_pieces(a, b, joints):
    xs = [a] + [j for j in joints if a < j < b] + [b]
    return list(zip(xs[:-1], xs[1:]))


def build_rig(J, M, stl_dir):
    z_tab = J["heights_z"]["table_top"] * mm
    tabs = J["tables"]
    for t in tabs:
        tb = S.folding_table(t["name"], t["x0"] * mm, t["y0"] * mm, M)
        tb.location = (0, 0, z_tab)
    # --- cross-bars, levelling feet, clamps
    for i, c in enumerate(J["cross_bars"]):
        xc = c["x_centre"] * mm
        hb = (c["z1"] - c["z0"]) * mm
        strut(f"xbar{i}", xc, 0.0, 0.762, z_tab, hb, M)                   # 1-5/8 in strut channel, slotted face up
        for jf in c["jack_feet"]:
            x, y = jf["x"] * mm, jf["y"] * mm
            cyl(f"pad{i}_{y:.3f}", 0.012, 0.004, (x, y, z_tab + 0.002), M["rubber"], seg=24, bevel=0)
            cyl(f"jack{i}_{y:.3f}", 0.004, 0.006, (x, y, z_tab + 0.007), M["steel"], seg=12, bevel=0)
        for cl in c["clamps"]:
            c_clamp(M, xc, cl["y"] * mm, z_tab, 1 if cl["y"] < 100 else -1, i, top=c["z1"] * mm)
    # --- beam, flat bar, rails, belt
    bm = J["beam"]
    for i, (a, b) in enumerate(seg_pieces(bm["x0"], bm["x1"], bm["piece_joints_x"])):
        S.Z_BEAM0 = bm["z0"] * mm
        S._beam(f"beam{i}", a * mm, b * mm, bm["y_centre"] * mm, M)
        if a > bm["x0"] and False:
            box(f"beamjoint{i}", (0.060, 0.082, 0.002), (a * mm, bm["y_centre"] * mm, bm["z0"] * mm - 0.001), M["alu"], bevel=0.0005)
    rl = J["rails"]
    for yy, jk in zip(rl["y"], ("joint_x_line_a", "joint_x_line_b")):
        for i, (a, b) in enumerate(seg_pieces(rl["x0"], rl["x1"], rl[jk])):
            box(f"rail{int(yy)}_{i}", ((b - a) * mm - 0.0004, 0.015, 0.010), ((a + b) / 2 * mm, yy * mm, (rl["z0"] + 5) * mm), M["rail_steel"], bevel=0.0004)
            for k in range(int((b - a) / 40)):
                cyl(f"rs{int(yy)}_{i}_{k}", 0.0028, 0.0012, ((a + 20 + k * 40) * mm, yy * mm, rl["z1"] * mm + 0.0003), M["steel"], seg=12, bevel=0)
    cb = J["carriage"]
    yc = bm["y_centre"] * mm
    # belt along the beam centre between the rails, clamps at the ends, end switches
    zb = cb["belt"]["z"] * mm
    box("belt_static", ((cb["belt"]["x1"] - cb["belt"]["x0"]) * mm, 0.0012, 0.006), ((cb["belt"]["x0"] + cb["belt"]["x1"]) / 2 * mm, yc, zb), M["belt"], bevel=0)
    for k, x in enumerate((cb["belt"]["x0"], cb["belt"]["x1"])):
        o = import_stl(stl_dir / "belt_clamp.stl", f"belt_clamp{k}", M["pla_orange"], loc=(x * mm - (0.015 if k == 0 else -0.015), yc - 0.007, zb - 0.004))
        sw = (J["stops"][0] - 170, J["stops"][-1] + 170)[k]
        box(f"endsw{k}", (0.020, 0.010, 0.010), (sw * mm, bm["y0"] * mm - 0.005, bm["z1"] * mm - 0.012), M["pla_black"], bevel=0.0008)
        cyl(f"endroller{k}", 0.004, 0.004, (sw * mm, bm["y0"] * mm - 0.012, bm["z1"] * mm - 0.012), M["steel"], axis="Y", seg=16, bevel=0)
    # --- shelf for the drag chain (plain 40 x 40 mm angle), bolted to the beam near face
    sh_x0, sh_x1 = bm["x0"] * mm + 0.1, bm["x1"] * mm - 0.1
    box("shelf", (sh_x1 - sh_x0, 0.060, 0.003), ((sh_x0 + sh_x1) / 2, 0.090, bm["z1"] * mm - 0.002 - 0.0015), M["alu"], bevel=0.0004)
    box("shelf_up", (sh_x1 - sh_x0, 0.003, 0.040), ((sh_x0 + sh_x1) / 2, 0.1185, bm["z1"] * mm - 0.002 - 0.020), M["alu"], bevel=0.0004)
    # --- table ballast: one 25 lb sandbag per table, strapped under the centre line
    for k, t in enumerate(tabs):
        xc = (t["x0"] + t["x1"]) / 2 * mm
        box(f"sandbag{k}", (0.45, 0.20, 0.09), (xc, 0.381, z_tab - 0.038 - 0.06), mat("canvas", (0.28, 0.30, 0.20, 1), 0, 0.9, bump=(300, 0.1)), bevel=0.03)
        for sx in (-0.18, 0.18):
            box(f"strap{k}_{sx}", (0.03, 0.25, 0.006), (xc + sx, 0.381, z_tab - 0.038 - 0.06), M["rubber"], bevel=0.001)


def strut(name, xc, y0, y1, z0, h, M):
    """1-5/8 in square strut channel along Y with the slot on top (two lips and a web)."""
    w, t = 0.0413, 0.0025
    mat_ = M["steel"]
    box(name + "_bot", (w, y1 - y0, t), (xc, (y0 + y1) / 2, z0 + t / 2), mat_, bevel=0.0006)
    for s_ in (-1, 1):
        box(f"{name}_side{s_}", (t, y1 - y0, h), (xc + s_ * (w - t) / 2, (y0 + y1) / 2, z0 + h / 2), mat_, bevel=0.0006)
        box(f"{name}_lip{s_}", (0.0115, y1 - y0, t), (xc + s_ * (w / 2 - 0.0115 / 2), (y0 + y1) / 2, z0 + h - t / 2), mat_, bevel=0.0006)


def c_clamp(M, xc, y_edge, z_tab, side, idx, top=None):
    """4 in C-clamp. side=+1: near edge (y=0, table body at +y); -1: far edge (y=0.762, body at -y). Lower jaw under the
    edge lip, screw pressing on the cross-bar top 10 mm in from its end."""
    s = side
    top = top or (z_tab + 0.010)                              # cross-bar top
    zlo = z_tab - 0.038 - 0.012                               # lower jaw bottom
    ztop_arm = top + 0.040
    y_sp = y_edge - s * 0.030                                 # spine just outside the table edge
    X = xc + 0.022 * 0                                        # clamp centred on the bar (x)
    w = 0.016
    box(f"clamp_spine{idx}_{side}", (w, 0.010, ztop_arm + 0.012 - zlo), (X, y_sp, (zlo + ztop_arm + 0.012) / 2), M["clamp"], bevel=0.003)
    box(f"clamp_jaw_lo{idx}_{side}", (w, 0.062, 0.012), (X, y_sp + s * 0.026, zlo + 0.006), M["clamp"], bevel=0.002)
    box(f"clamp_arm_up{idx}_{side}", (w, 0.062, 0.012), (X, y_sp + s * 0.026, ztop_arm + 0.006), M["clamp"], bevel=0.002)
    ys = y_edge + s * 0.010
    cyl(f"clamp_screw{idx}_{side}", 0.0055, ztop_arm - top + 0.020, (X, ys, top + (ztop_arm - top + 0.020) / 2), M["steel"], seg=16, bevel=0)
    cyl(f"clamp_pad{idx}_{side}", 0.011, 0.004, (X, ys, top + 0.002), M["steel"], seg=24, bevel=0)
    cyl(f"clamp_handle{idx}_{side}", 0.0032, 0.085, (X, ys, ztop_arm + 0.020 + 0.012), M["steel"], axis="X", seg=12, bevel=0)
    for e in (-1, 1):
        cyl(f"clamp_knob{idx}_{side}_{e}", 0.0065, 0.008, (X + e * 0.0425, ys, ztop_arm + 0.032), M["steel"], seg=12, bevel=0)
    cyl(f"clamp_pad_lo{idx}_{side}", 0.012, 0.004, (X, ys, z_tab - 0.038 - 0.002), M["rubber"], seg=24, bevel=0)


def build_carriage(J, M, parent, stl_dir):
    """Carriage, parent empty at the pan axis in plan (y = beam centre) and at table-top height z = 0 of the sim frame
    (sim z = 0 is the cross-bar top, 747 mm, for the (a) board reading; see build_scene)."""
    zt = J["heights_z"]["table_top"] * mm
    cb = J["carriage"]
    yc = J["beam"]["y_centre"] * mm
    z_blk = J["heights_z"]["rail_top"] * mm - 0.010           # block foot = rail foot
    z_plate0, z_plate1 = cb["plate_z"][0] * mm, cb["plate_z"][1] * mm
    # parent frame: origin (stop x, yc, z of sim zero); store absolute z offsets relative to that
    z0 = parent.get("z0", J["heights_z"]["table_top"] * mm)
    def L(dx, y, z):                                            # plate/world point relative to the pan axis
        return (dx * mm, (y * mm - yc), z * mm - z0)
    pl = import_stl(stl_dir / "carriage_plate_across.stl", "plate", M["alu_dark"], loc=(0, 0, z_plate1 - z0), parent=parent)
    for b in cb["blocks"]:
        bx, by = b["dx"], b["y"]
        box(f"blk_{bx}_{by}", (0.0588, 0.032, 0.016 - 0.0005), (bx * mm, by * mm - yc, (z_plate0 - 0.008) - z0), M["block"], bevel=0.0012, parent=parent)
        for sy in (-1, 1):
            box(f"blkcap_{bx}_{by}_{sy}", (0.004, 0.030, 0.012), (bx * mm + sy * 0.0314, by * mm - yc, (z_plate0 - 0.008) - z0), M["rubber"], bevel=0.0005, parent=parent)
    # motor on the plate's +x end: NEMA17 42 x 42 x 48, shaft along Y; printed mount; pulley and idlers
    mx = cb["motor"]["dx"] * mm
    my0, my1 = cb["motor"]["y_range"][0] * mm - yc, cb["motor"]["y_range"][1] * mm - yc
    zbase = z_plate1 - z0
    mm_ = import_stl(stl_dir / "motor_mount.stl", "motor_mount", M["pla_orange"], loc=(mx - 0.040, (cb["motor"]["y_range"][0] - 6) * mm - yc, zbase), rot=(0, 0, 0), parent=parent)
    box("nema17", (0.042, 0.048, 0.042), (mx, (my0 + my1) / 2, zbase + 0.021 + 0.006), M["alu_dark"], bevel=0.0015, parent=parent)
    cyl("nema_shaft", 0.0025, 0.022, (mx, my0 - 0.009, zbase + 0.027), M["steel"], axis="Y", seg=16, bevel=0, parent=parent)
    cyl("pulley20T", 0.0085, 0.012, (mx - 0.015, (cb["motor"]["y_range"][0]) * mm - yc - 0.004, zbase + 0.027), M["alu"], axis="Y", seg=40, bevel=0.0004, parent=parent)
    for k, dx in enumerate(cb["motor"]["idlers_dx"]):
        ib = import_stl(stl_dir / "idler_bracket.stl", f"idler{k}", M["pla_orange"], loc=(dx * mm - 0.015, -0.012 + 0.014, z_plate0 - z0 - 0.020 + 0.006), parent=parent) if False else None
    # flag on the plate's near edge, dx = 0
    ef = import_stl(stl_dir / "endstop_flag.stl", "endstop_flag", M["pla_orange"], loc=(-0.020, (cb["plate_y_range"][0]) * mm - yc + 0.001, zbase), parent=parent)
    # belt run on the carriage: up through the plate slots over the pulley (a thin loop)
    zbelt = cb["belt"]["z"] * mm - z0
    pts = [(-0.200, 0.0, zbelt), (cb["motor"]["idlers_dx"][0] * mm - 0.010, 0.0, zbelt), (cb["motor"]["idlers_dx"][0] * mm, 0.0, zbase + 0.0),
           (mx - 0.015, cb["motor"]["y_range"][0] * mm - yc - 0.004, zbase + 0.0185), (mx, 0.0, zbase), (mx + 0.010, 0.0, zbelt), (0.250, 0.0, zbelt)]
    # (belt continues beyond the carriage along the static belt; this stub only shows the loop over the pulley)
    curve_tube("belt_loop", pts[1:-1], 0.0012, M["belt"], parent=parent)
    return parent
