"""Loader for hardware/simul_rail/layout_10ft_D.json (the canonical 10 ft option D geometry, #593), for the sim. Pure json + python, no MuJoCo.

Nothing on main changes behaviour unless a script calls this: it adapts the file to the shapes the B-wood scripts already read.

    from simul_layout_10ft import load, compat_bwood, graveyard_for, static_boxes, platform_boxes
    J = load()                                  # rev is J["rev"]: RECORD IT IN EVERY RESULT
    Jb = compat_bwood(J)                        # same keys as layout_Bwood_lean.json: rail_bwood.build(Jb, board_index, ...) works unchanged
    L = L.with_(**graveyard_for(J, "R2B0", pool=False))     # sliding-graveyard slots of one board (world metres, carriage x = pan axis)
    L = L.with_(extra_statics=L.extra_statics + static_boxes(J))      # tubes, saddles, end stops
    boxes = platform_boxes(J, platform_x)       # plank, trucks, mast post, camera head, Pi box at this platform position (they ride with the carriage)

World frame of the sim: y_world = y + world_y_offset_mm (the rail line is y = 609.6 as in layout_Bwood); all outputs of the functions below are metres
except compat_bwood (mm, like layout_Bwood). Slot heights: the sim's `graveyard_pads` stand the slots on a pad flush with the BOARD top (20 mm); the real slots are on the
bare table surface, 20 mm lower: the pads here are returned at the board top as the sim expects, and `slot_surface_below_board_top_mm` says by how much that differs.
"""
import json
from pathlib import Path

MM = 0.001
DEFAULT = Path(__file__).resolve().parents[2] / "hardware" / "simul_rail" / "layout_10ft_D.json"


def load(path=None):
    return json.loads(Path(path or DEFAULT).read_text())


def _board_index(J, bid):
    bds = sorted(J["boards"], key=lambda b: (b["row"], b["index"]))
    return [b["id"] for b in bds].index(bid)


def compat_bwood(J):
    """A dict with the keys rail_bwood.build / reach_bwood read from layout_Bwood_lean.json, in the Bwood world frame (mm, rail at y = 609.6)."""
    off = J["world_y_offset_mm"]
    boards = []
    for b in J["boards"]:
        boards.append({"row": b["row"], "index": b["index"], "centre_x": b["centre_x"], "x_left": b["x_left"], "x_right": b["x_right"],
                       "y_near": b["y_near"] + off, "y_far": b["y_far"] + off, "square_mm": b["square_mm"], "border_mm": b["border_mm"], "thickness_mm": b["thickness_mm"],
                       "yaw_deg": b["yaw_deg"], "id": b["id"], "station_pan_x": b["station_pan_x"]})
    T = J["table"]
    return {"variant": f"10ft-D rev {J['rev']}", "rev": J["rev"], "table": {"x0": T["x0"], "x1": T["x1"], "y0": 0.0, "y1": T["width"], "top_z": J["table_top_z_world"]},
            "boards": boards, "carriage_travel_x": list(J["travel"].get("commandable_pan_axis_x", J["travel"]["pan_axis_x"])), "carriage": {"base_height_above_table_mm": J["platform"]["top_above_table"], "base_yaw_deg": J["platform"].get("base_yaw_deg", -2.5),
            "pan_axis_in_plate_x": J["platform"]["pan_axis_offset"]}, "heights_z": {"table_top": J["table_top_z_world"], "base_height_above_table": J["platform"]["top_above_table"]}}


def graveyard_for(J, board_id, pool=None):
    """Layout.with_ kwargs for one board's captured-piece slots: graveyard_slots ((x, y, carriage_x), ...) and graveyard_pads ((cx, cy, hx, hy), ...), world metres.
    carriage_x is the PAN AXIS x that serves the slot (station_pan_x). Slot order = the file's `n`.
    pool=False (default, the classic 17-slot list): the row's shared spare queens n 0, 1 are the sim's slots 0, 1, then the board's captures n 2..16.
    pool=True (needs Layout.spare_pool / spare_per_colour from #596): all 4 pool slots (n 0, 1 = white queens, n 2, 3 = black queens) then the captures: 19 slots, spare_per_colour 2."""
    if pool is None:
        raise ValueError("graveyard_for needs pool=True (the row's shared spare-queen pool, 19 slots: needs Layout.spare_pool from #596) or pool=False (the classic 17-slot list, whose slots 0 and 1 are the row pool's two WHITE queens: only for layouts without colour-by-slot spares); audit 3 N8")
    off = J["world_y_offset_mm"]
    allS = J["captured_slots"]["slots"]
    caps = sorted((s for s in allS if s["board"] == board_id), key=lambda s: s["n"])
    pl = sorted((s for s in allS if s["board"] == board_id[:2] + "POOL"), key=lambda s: s["n"])
    S = (pl if pool else pl[:2]) + caps if caps else []
    if not S:
        raise KeyError(board_id)
    p = J["captured_slots"]["pitch"]
    slots = tuple((s["x"] * MM, (s["y"] + off) * MM, s["station_pan_x"] * MM) for s in S)
    pads = tuple((s["x"] * MM, (s["y"] + off) * MM, p / 2 * MM, p / 2 * MM) for s in S)
    out = {"graveyard_slots": slots, "graveyard_pads": pads, "human_keeps_captures": True}
    if pool:
        out.update(spare_per_colour=2, spare_pool=True)
    return out


def static_boxes(J):
    """extra_statics tuples ('box', cx, cy, z0, hx, hy, hz) (world metres, z0 above the table top) for what never moves: tubes, saddles, end stops."""
    off, R = J["world_y_offset_mm"], J["rail"]
    r = R["tube_od"] / 2
    zc = R["tube_axis_z_above_table"]
    out = []
    for y in R["tubes_y"]:
        out.append(("box", (R["tube_x0"] + R["tube_x1"]) / 2 * MM, (y + off) * MM, (zc - r) * MM, (R["tube_x1"] - R["tube_x0"]) / 2 * MM, r * MM, 2 * r * MM))
        for x in R["saddle_x"]:
            out.append(("box", x * MM, (y + off) * MM, 0.0, R["saddle_len"] / 2 * MM, R.get("saddle_half_width", 6.5) * MM, R.get("saddle_height", zc - r) * MM))
        for x in R["end_stop_x"]:
            out.append(("box", (x - R["end_stop_len"] / 2 if x < 1000 else x + R["end_stop_len"] / 2) * MM, (y + off) * MM, 0.0, R["end_stop_len"] / 2 * MM, R.get("end_stop_half_width", 25.0) * MM, R.get("end_stop_height", 32.0) * MM))
    bp = J["platform"]["belt_anchor_posts"]                # the belt anchor posts on the end joists (static: audit 2 B2/M10)
    for x in bp["x_centres"]:
        out.append(("box", x * MM, (bp["y"] + off) * MM, bp["z"][0] * MM, bp["footprint"][0] / 2 * MM, bp["y_half"] * MM, (bp["z"][1] - bp["z"][0]) * MM))
    return tuple(out)


def platform_boxes(J, platform_x):
    # NOT static: these bodies ride the carriage. Valid only for the platform position given; a sim that slides the carriage must move them with it (NOT done: the scene has no carriage-attached boxes yet).
    """Boxes of the carriage body at platform-centre x `platform_x` (mm), world metres: plank, 4 trucks, servo cradle, mast post, camera head, Pi box."""
    P, off = J["platform"], J["world_y_offset_mm"]
    pl, top = P["plank"], P["top_above_table"]
    out = []

    def box(x0, x1, y0, y1, z0, z1):
        out.append(("box", (platform_x + (x0 + x1) / 2) * MM, ((y0 + y1) / 2 + off) * MM, z0 * MM, (x1 - x0) / 2 * MM, (y1 - y0) / 2 * MM, (z1 - z0) * MM))

    box(pl["x0"], pl["x1"], pl["y0"], pl["y1"], top - pl["thickness"], top)
    hw = P["truck_half_width_y"]
    for tx in P["truck_x"]:
        for sgn in (-1, 1):
            ty = sgn * J["rail"]["tubes_y"][1]
            box(tx - P["truck_len"] / 2, tx + P["truck_len"] / 2, ty - hw, ty + hw, J["rail"]["tube_axis_z_above_table"] - 12.0, J["rail"]["tube_axis_z_above_table"] + 12.0)
    m = P["mast"]
    s = m["post_size"] / 2
    box(m["post_x"] - s, m["post_x"] + s, m["post_y"] - s, m["post_y"] + s, m["z0"], m["z1"])
    h = m["camera_head"]
    box(h["x0"], h["x1"], h["y0"], h["y1"], h["z0"], h["z1"])
    cr = P["servo_cradle"]
    box(cr["x0"], cr["x1"], cr["y0"], cr["y1"], top, top + cr["height_above_plank_max"])
    q = m["pi_box"]
    box(q["x0"], q["x1"], q["y0"], q["y1"], q["z0"], q["z1"])
    return tuple(out)


BASE_TO_PAN_MM = 38.8        # so101_long.xml: the shoulder-pan axis is 38.8 mm ahead of the arm base origin (carriage rev 4); the sim's carriage body origin is the base origin


def carriage_boxes(J, parts=("plank", "cradle", "mast", "head", "pi", "towers", "dc", "foot", "camera_bodies", "trucks", "loop")):
    """Collision boxes that RIDE with the carriage, for `Layout.with_(carriage_boxes=...)` (scene.build adds them to the carriage body, so they move with the rail joint).
    Frame: the carriage body = the arm base origin; x ahead along the rail (the arm faces +x), z above the platform top (62 mm over the table). Metres, ('box', cx, cy, z0, hx, hy, hz).
    Trucks are left out on purpose (they hang between the tubes, below anything the arm or a piece can touch, and would collide with the static tubes). The arm's -2.5 deg base yaw
    shifts y by under 2 mm and is ignored."""
    P = J["platform"]
    top = P["top_above_table"]
    dx = BASE_TO_PAN_MM - P["pan_axis_offset"]            # platform x -> carriage-body x
    out = []

    def box(x0, x1, y0, y1, z0, z1):                       # platform-frame mm, z above the TABLE
        out.append(("box", ((x0 + x1) / 2 + dx) * MM, (y0 + y1) / 2 * MM, (z0 - top) * MM, (x1 - x0) / 2 * MM, (y1 - y0) / 2 * MM, (z1 - z0) * MM))

    pl, m = P["plank"], P["mast"]
    if "plank" in parts:
        box(pl["x0"], pl["x1"], pl["y0"], pl["y1"], top - pl["thickness"], top)
    if "cradle" in parts:
        cr = P["servo_cradle"]
        box(cr["x0"], cr["x1"], cr["y0"], cr["y1"], top, top + cr["height_above_plank_max"])
    if "mast" in parts:
        s = m["post_size"] / 2
        box(m["post_x"] - s, m["post_x"] + s, m["post_y"] - s, m["post_y"] + s, m["z0"], m["z1"])
    if "head" in parts:
        h = m["camera_head"]
        box(h["x0"], h["x1"], h["y0"], h["y1"], h["z0"], h["z1"])
    if "pi" in parts:
        q = m["pi_box"]
        box(q["x0"], q["x1"], q["y0"], q["y1"], q["z0"], q["z1"])
    if "dc" in parts:                                      # the 5 V converter on the post's rear face (carriage rev 5d): both candidate envelopes, the arm must clear whichever is fitted
        for key in ("ddr_60g_5", "rsd_60g_5"):
            q = m["dc_converter"][key]
            box(q["x0"], q["x1"], q["y0"], q["y1"], q["z0"], q["z1"])
    if "towers" in parts:                                  # the front trucks' towers stand above the plank (carriage item H)
        for key in ("front_truck_towers", "rear_truck_towers"):
            t = P[key]
            for sgn in (-1, 1):
                ys = sorted((sgn * t["abs_y"][0], sgn * t["abs_y"][1]))
                box(t["x"][0], t["x"][1], ys[0], ys[1], top, top + t["height_above_plank"])
    if "foot" in parts:
        q = m["mast_foot"]
        box(q["x0"], q["x1"], q["y0"], q["y1"], q["z0"], q["z1"])
    if "camera_bodies" in parts:
        cb = m["camera_bodies"]
        for cam in J["cameras"]:
            box(cam["platform_x"] - cb["size"][0] / 2, cam["platform_x"] + cb["size"][0] / 2, cam["platform_y"] - cb["size"][1] / 2, cam["platform_y"] + cb["size"][1] / 2, cb["z0"], cb["z1"])
    if "trucks" in parts:                                  # outer walls only (the tube-bore side would overlap the static tubes)
        w = P["truck_outer_walls"]
        for tx in w["x_centres"]:
            for sgn in (-1, 1):
                ys = sorted((sgn * w["abs_y"][0], sgn * w["abs_y"][1]))
                box(tx - w["len"] / 2, tx + w["len"] / 2, ys[0], ys[1], w["z"][0], w["z"][1])
    if "loop" in parts:                                    # the cable loop and the bungee post (audit 3 S10): carriage's placeholder envelope behind the Pi box, above the plank
        e = m["cable_loop_and_bungee_post"]
        v = e["envelope"]
        for _ in range(2):                                 # the loop, then the post (same envelope until carriage gives the post's own size)
            box(v["x0"], v["x1"], v["y0"], v["y1"], e["box_z_from"], v["z1"])
    return tuple(out)
