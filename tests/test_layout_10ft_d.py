"""hardware/simul_rail/layout_10ft_D.json: the canonical 10 ft option D geometry (#593). Pure JSON geometry, no MuJoCo.
Every check names what it protects; a failure here means the drawings, the sim and rail_stops.py would disagree."""
import importlib.util
import itertools
import json
import math
import pytest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
LAYOUT = ROOT / "hardware/simul_rail/layout_10ft_D.json"
L = json.loads(LAYOUT.read_text())
T = L["table"]
RAIL_STRIP = 75.0           # |y| < 75 belongs to the platform, the tubes and the saddles


def rect(cx, cy, w, h):
    return (cx - w / 2, cx + w / 2, cy - h / 2, cy + h / 2)


def overlap(a, b, tol=1e-6):
    return a[0] < b[1] - tol and b[0] < a[1] - tol and a[2] < b[3] - tol and b[2] < a[3] - tol


def inside_table(r):
    return r[0] >= T["x0"] - 1e-6 and r[1] <= T["x1"] + 1e-6 and r[2] >= T["y0"] - 1e-6 and r[3] <= T["y1"] + 1e-6


def board_rect(b):
    return (b["x_left"], b["x_right"], min(b["y_near"], b["y_far"]), max(b["y_near"], b["y_far"]))


def tile_rect(t):
    return rect(t["x"], t["y"], t["w_x"], t["l_y"])


def slot_rect(s):
    p = s["pad_mm"]                                  # the pad (45 mm in rev 11), not the 57 mm pitch cell
    return rect(s["x"], s["y"], p, p)


def test_rev_and_units():
    assert isinstance(L["rev"], int) and L["rev"] >= 1
    assert L["units"] == "mm" and L["changelog"] and any(f"rev {L['rev']}" in c for c in L["changelog"])
    assert (T["x1"] - T["x0"], T["width"]) == (3048.0, 1219.2)                 # 10 ft x 4 ft; a metres value here would be 3.048


def test_json_matches_generator():
    spec = importlib.util.spec_from_file_location("gen", ROOT / "hardware/simul_rail/tools/gen_layout_10ft_D.py")
    g = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(g)
    assert json.loads(json.dumps(g.with_camera_numbers(g.build()))) == L, "layout_10ft_D.json is stale: rerun hardware/simul_rail/tools/gen_layout_10ft_D.py"


def test_boards_on_table_clear_of_rail_and_each_other():
    bs = L["boards"]
    assert len(bs) == 8 and sorted(b["centre_x"] for b in bs[:4]) == [c + L["board_shift_x"] for c in (567.0, 1205.0, 1843.0, 2481.0)]
    for b in bs:
        r = board_rect(b)
        assert inside_table(r), b["id"]
        assert abs(b["x_right"] - b["x_left"]) == 508.0 and abs(b["y_far"] - b["y_near"]) == 508.0
        assert min(abs(b["y_near"]), abs(b["y_far"])) == 78.0
        assert 8 * b["square_mm"] + 2 * b["border_mm"] == 508.0
        assert b["station_pan_x"] == b["centre_x"] + L["board_station_dx"]
    for a, b in itertools.combinations(bs, 2):
        assert not overlap(board_rect(a), board_rect(b)), (a["id"], b["id"])


def test_tiles_panels_slots_do_not_overlap_anything():
    boards = [board_rect(b) for b in L["boards"]]
    tiles = L["charuco"]["tiles"]
    loose = L["charuco"]["loose_spares"]                       # rev 11: T2a/T2b are printed but NOT mounted (the right-end slot field needs their area)
    assert len(tiles) == 14 and sorted(t["tile"] for t in tiles) == list(range(14)) and sorted(t["tile"] for t in loose) == [14, 15]
    items = [("tile " + t["name"], tile_rect(t)) for t in tiles] + [(f"slot {s['board']}#{s['n']}", slot_rect(s)) for s in L["captured_slots"]["slots"]]
    for name, r in items:
        assert inside_table(r), name
        assert r[2] >= RAIL_STRIP - 1e-6 or r[3] <= -RAIL_STRIP + 1e-6, f"{name} in the rail strip"
        for i, b in enumerate(boards):
            assert not overlap(r, b), (name, L["boards"][i]["id"])
    for (na, ra), (nb, rb) in itertools.combinations(items, 2):
        assert not overlap(ra, rb), (na, nb)


def test_gap_panels_sit_between_boards_with_20mm_each_side():
    for t in L["charuco"]["tiles"]:
        if t["kind"] != "gap":
            continue
        left = max(b["x_right"] for b in L["boards"] if b["x_right"] <= t["x"])
        right = min(b["x_left"] for b in L["boards"] if b["x_left"] >= t["x"])
        assert (t["x"] - t["w_x"] / 2) - left >= 20.0 - 1e-6 and right - (t["x"] + t["w_x"] / 2) >= 20.0 - 1e-6, t["name"]


def test_travel_agrees_with_stops_and_truck_length():
    R, P, Tv = L["rail"], L["platform"], L["travel"]
    assert R["end_stop_x"] == [R["end_stop_len"], R["tube_x1"] - R["end_stop_len"]]
    rear = min(P["truck_x"]) - P["truck_len"] / 2
    front = max(P["truck_x"]) + P["truck_len"] / 2
    lo, hi = R["end_stop_x"][0] - rear, R["end_stop_x"][1] - front
    assert (round(Tv["platform_centre_x"][0], 6), round(Tv["platform_centre_x"][1], 6)) == (round(lo, 6), round(hi, 6))
    assert abs(Tv["stroke_mm"] - (hi - lo)) < 1e-6
    assert [round(v, 6) for v in Tv["pan_axis_x"]] == [round(lo + P["pan_axis_offset"], 6), round(hi + P["pan_axis_offset"], 6)]
    lo_f, hi_f = P["pan_axis_offset_range_feasible"]
    assert lo_f <= P["pan_axis_offset"] <= hi_f
    assert P["plank"]["x1"] - P["plank"]["x0"] == 525.0 and P["top_above_table"] == 62.0


def test_stations_and_slot_stations_are_reachable_by_the_carriage():
    """Every station, board AND slot, lies inside what the DRIVER will accept (soft limits), not just stop to stop (audit 2 B1)."""
    lo, hi = L["travel"]["commandable_pan_axis_x"]
    T = L["travel"]
    assert lo == T["pan_axis_x"][0] + T["driver"]["home_backoff_mm"] and hi == T["pan_axis_x"][1] - T["driver"]["far_soft_margin_mm"]
    for b in L["boards"]:
        assert lo <= b["station_pan_x"] <= hi, b["id"]
    for s in L["captured_slots"]["slots"]:
        assert lo <= s["station_pan_x"] <= hi, s


def test_saddles_on_the_tube_and_off_the_seams():
    R = L["rail"]
    xs = R["saddle_x"]
    assert len(xs) == 8 and xs == sorted(xs) and len(R["tubes_y"]) == 2          # 8 per tube, 16 in all
    for x in xs:
        assert R["tube_x0"] + R["end_stop_len"] < x - R["saddle_len"] / 2 and x + R["saddle_len"] / 2 < R["tube_x1"] - R["end_stop_len"]
        for seam in R["seams_x"]:
            assert abs(x - seam) >= R["saddle_seam_clearance_min"] + R["saddle_len"] / 2, (x, seam)
    assert R["tubes_y"] == [-41.0, 41.0]
    assert [round(x - 1524.0, 6) for x in xs] == [-round(x - 1524.0, 6) for x in reversed(xs)]       # the table agent's saddles are symmetric about 1524


def test_slot_counts_and_attribution():
    """Rev 11: 15 captures per board (n 2..16) and a shared 4-slot spare-queen pool per row (R{row}POOL n 0..3)."""
    S = L["captured_slots"]
    per = {}
    for s in S["slots"]:
        per.setdefault(s["board"], []).append(s["n"])
    assert sorted(per) == sorted([b["id"] for b in L["boards"]] + ["R1POOL", "R2POOL"])
    for k, ids in per.items():
        assert sorted(ids) == (list(range(S["spare_pool_per_row"])) if k.endswith("POOL") else list(range(2, S["per_board"]))), k
    cap = S["capacity"]
    assert cap["need_per_row"] == 64 and all(m >= 0 for m in cap["margin_per_row"]), cap
    assert len(S["slots"]) == 2 * 64


def test_cameras_are_the_option_c_pairs():
    cams = L["cameras"]
    assert len(cams) == 4
    assert {(c["platform_x"], abs(c["platform_y"]), c["z_above_table"]) for c in cams} == {(-365.0, 75.0, 676.0), (-215.0, 75.0, 676.0)}


def _camera_report():
    spec = importlib.util.spec_from_file_location("camcheck", ROOT / "hardware/simul_rail/tools/check_layout_10ft_D_cameras.py")
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    import contextlib
    import io
    with contextlib.redirect_stdout(io.StringIO()):
        return m.main(LAYOUT)


def test_camera_coverage_at_every_station_and_both_travel_limits():
    """Option C's pairs (81 deg, 1920 px, ASSUMED models) at every board station: all 64 squares of the board in view and at least 2 ChArUco tiles
    (20 corners, localizer MIN_CORNERS is 8). At the two travel limits (slides): at least 2 tiles, so 8+ corners and a yaw lever."""
    for r in _camera_report():
        assert r["rev"] == L["rev"]
        if r["stop"].startswith("station_"):
            bid = r["stop"][len("station_"):]
            assert r["squares"][bid] == 64 and r["piece_tops"][bid] == 64, r
            assert r["n_tiles"] >= 2, r
        else:
            want = L["camera_assumption"]["tiles_at_travel_limits"][r["stop"]]        # rev 11 trade, stated in the file: 2 tiles at the near limit, none at the far limit (T2a/T2b are loose)
            assert r["n_tiles"] == want and (want == 0 or r["corners"] >= 8), r
            assert want == 2 or r["stop"] == "limit_hi", r


def _loader():
    import sys
    sys.path.insert(0, str(ROOT / "ik_chess" / "scripts"))
    import simul_layout_10ft as m
    return m


def test_sim_loader_feeds_rail_bwood_build_and_slots_and_boxes():
    """The B-wood scripts' build() takes the compat dict unchanged; slots and boxes come out in world metres with the rail at y = 0.6096."""
    import sys
    sys.path.insert(0, str(ROOT / "ik_chess"))
    sys.path.insert(0, str(ROOT / "ik_chess" / "scripts"))
    m = _loader()
    import rail_bwood
    J = m.load()
    Jb = m.compat_bwood(J)
    assert Jb["table"]["y1"] == 1219.2 and Jb["carriage_travel_x"] == [192.2, 2778.0] and Jb["carriage"]["base_yaw_deg"] == L["platform"]["base_yaw_deg"]
    for bi in (0, 3, 4, 7):
        Lb, bd = rail_bwood.build(Jb, bi)
        assert abs(Lb.center[0] - bd["centre_x"] * 0.001) < 1e-9
        assert abs(Lb.arm_raise - 0.062) < 1e-9
        assert Lb.rail_axis[2] < 0 < Lb.rail_axis[3] or Lb.rail_axis[2] < Lb.rail_axis[3]
    g = m.graveyard_for(J, "R2B0", pool=False)
    assert len(g["graveyard_slots"]) == 17 and all(0.1922 - 1e-9 <= s[2] <= 2.778 + 1e-9 and 0.6096 < s[1] < 1.2192 for s in g["graveyard_slots"])
    g1 = m.graveyard_for(J, "R1B3", pool=False)
    assert all(0.0 < s[1] < 0.6096 for s in g1["graveyard_slots"])
    sb = m.static_boxes(J)
    assert len(sb) == 2 + 16 + 4 + 2 and all(b[0] == "box" for b in sb)
    pb = m.platform_boxes(J, 1000.0)
    assert len(pb) == 1 + 4 + 1 + 3 and abs(pb[0][1] - (1000.0 + (J["platform"]["plank"]["x0"] + J["platform"]["plank"]["x1"]) / 2) * 1e-3) < 1e-9


def test_slot_order_and_trip_times_nearest_end():
    """n = 0, 1 are the spare queens (rig tray convention), n >= 2 captures; each board's slots are at its nearest table end, and the trip model gives seconds per capture."""
    import sys
    sys.path.insert(0, str(ROOT / "hardware/simul_rail/tools"))
    import slot_trip_times_10ft_D as trips
    assert abs(trips.move_s(1000.0) - (1000 / 70.0 + 70.0 / 400.0)) < 1e-9 and trips.move_s(0) == 0.0
    assert abs(trips.move_s(5.0) - 2 * (5.0 / 400.0) ** 0.5) < 1e-9
    r = trips.main(LAYOUT)
    assert r["rev"] == L["rev"] and r["all_captures"]["n"] == 120
    mid = L["table"]["x1"] / 2
    over = L["captured_slots"]["overflow_to_far_end"]                          # board 1's last captures (rev 11) sit at the right end: ~1.8 m carriage trip
    for s in L["captured_slots"]["slots"]:
        if s["board"].endswith("POOL"):
            continue
        b = next(b for b in L["boards"] if b["id"] == s["board"])
        if s["board"].endswith("B1") and s["n"] >= over["from_n"]:
            assert s["x"] > mid, s
            continue
        assert (s["x"] < mid) == (b["centre_x"] < mid), s                     # nearest end
        assert (s["y"] > 0) == (b["row"] == 2), s                              # same side of the rail as its board


def test_carriage_boxes_ride_with_the_carriage_in_the_scene():
    """MuJoCo scene build (no stepping): the platform boxes are geoms of the carriage body, so sliding the rail joint moves every one of them by exactly the slide; the layout without
    carriage_boxes has none (default behaviour unchanged)."""
    import sys
    sys.path.insert(0, str(ROOT / "ik_chess"))
    sys.path.insert(0, str(ROOT / "ik_chess" / "scripts"))
    import mujoco
    import numpy as np
    import rail_bwood
    from ik_chess import scene
    m = _loader()
    J = m.load()
    Lb, _ = rail_bwood.build(m.compat_bwood(J), 1)
    cb = m.carriage_boxes(J)
    assert len(cb) == 22 and Lb.carriage_boxes == ()
    plain = scene.build(Lb, with_pieces=False, arm="ext:140,150")
    withb = scene.build(Lb.with_(carriage_boxes=cb), with_pieces=False, arm="ext:140,150")
    mp, mw = (x[0] if isinstance(x, tuple) else x for x in (plain, withb))
    assert not [g for g in range(mp.ngeom) if (mujoco.mj_id2name(mp, mujoco.mjtObj.mjOBJ_GEOM, g) or "").startswith("r0_cb")]
    ids = [g for g in range(mw.ngeom) if (mujoco.mj_id2name(mw, mujoco.mjtObj.mjOBJ_GEOM, g) or "").startswith("r0_cb")]
    assert len(ids) == 22
    d = mujoco.MjData(mw)
    jq = mw.joint("r0_rail").qposadr[0]
    mujoco.mj_forward(mw, d)
    p0 = d.geom_xpos[ids].copy()
    d.qpos[jq] += 0.3
    mujoco.mj_forward(mw, d)
    assert np.allclose(d.geom_xpos[ids] - p0, [0.3, 0.0, 0.0], atol=1e-9)
    # world position of the mast post: platform x -190 relative to the pan axis - 48
    post = d.geom_xpos[ids[2]]
    pan_x = d.xpos[mw.body("r0_carriage").id][0] + 0.0388
    assert abs(post[0] - (pan_x - 0.048 - 0.190)) < 2e-3


# STL bounding boxes of carriage's printed parts (hardware/simul_rail/stl_d/*.stl on #591 at a0735c28, binary STL, mm, part-local frames); recorded here so the boxes are checked without the STL files
STL_BOUNDS = {"mast_foot": ([-222.0, -55.0, 0.0], [-118.0, 55.0, 36.0]), "servo_cradle": ([-30.0, -24.0, 0.0], [30.0, 24.0, 16.0]), "pi_box": ([-63.0, 0.0, 0.0], [63.0, 106.0, 56.0]),
              "end_stop": ([-15.0, -25.0, 0.0], [15.0, 25.0, 32.0]), "tube_saddle": ([-20.0, -6.5, 0.0], [20.0, 6.5, 20.04]), "dc_plate": ([-46.0, 0.0, 0.0], [46.0, 60.0, 7.0]),
              "dc_plate_rsd": ([-70.0, 0.0, 0.0], [70.0, 110.0, 7.0]), "truck": ([0.0, -34.0, -28.0], [64.0, 34.0, 41.0])}


def test_file_boxes_match_the_stl_bounds_of_the_printed_parts():
    """Audit 2 M10/M7: every part box in the file agrees with its STL (the cradle was 10 mm too narrow in rev 10)."""
    P, R = L["platform"], L["rail"]
    mf = P["mast"]["mast_foot"]
    lo, hi = STL_BOUNDS["mast_foot"]
    assert (mf["x0"], mf["x1"], mf["y0"], mf["y1"], mf["z1"] - mf["z0"]) == (lo[0], hi[0], lo[1], hi[1], hi[2])
    cr, (lo, hi) = P["servo_cradle"], STL_BOUNDS["servo_cradle"]
    ax = cr["servo_axis"]
    assert (cr["x0"], cr["x1"]) == (ax[0] + lo[0], ax[0] + hi[0]) and (round(cr["y0"], 6), round(cr["y1"], 6)) == (round(ax[1] + lo[1], 6), round(ax[1] + hi[1], 6))
    pb, (lo, hi) = P["mast"]["pi_box"], STL_BOUNDS["pi_box"]
    assert (pb["y0"], pb["y1"]) == (lo[0], hi[0]) and pb["z1"] - pb["z0"] == hi[1] and abs(pb["x1"] - pb["x0"]) == hi[2]       # local X = platform y, Y = z up, Z = rearward
    lo, hi = STL_BOUNDS["end_stop"]
    assert (R["end_stop_len"], R["end_stop_half_width"], R["end_stop_height"]) == (hi[0] - lo[0], hi[1], hi[2])
    lo, hi = STL_BOUNDS["tube_saddle"]
    assert (R["saddle_len"], R["saddle_half_width"]) == (hi[0] - lo[0], hi[1]) and abs(R["saddle_height"] - hi[2]) < 0.1
    d = P["mast"]["dc_converter"]
    lo, hi = STL_BOUNDS["dc_plate"]
    assert d["ddr_60g_5"]["y1"] - d["ddr_60g_5"]["y0"] == hi[0] - lo[0]
    lo, hi = STL_BOUNDS["dc_plate_rsd"]
    assert d["rsd_60g_5"]["y1"] - d["rsd_60g_5"]["y0"] <= hi[0] - lo[0] - 12.0 and d["rsd_60g_5"]["z1"] - d["rsd_60g_5"]["z0"] == 60.0       # the rsd envelope is the converter on the plate
    assert P["truck_len"] == STL_BOUNDS["truck"][1][0] - STL_BOUNDS["truck"][0][0]


# ---- one file, no drift: the same pin sits in tests/test_rail_stops.py of the software-constants PR (#596), which carries a COPY of this file until #594 lands ----
PIN_REV = 13
PIN_SHA256 = "b7fed5b7f6e6b2f883d6e43d76dd2a4f6dfd2fa076ead886d8b918375aac33e6"
PIN_DRIVER_STROKE_MM = 2605.8          # CarriageConfig.for_layout().stroke_mm = travel.stroke_mm - home_backoff_mm (10)


def test_layout_file_is_the_pinned_revision():
    """A rev bump must change this pin AND the pin in #596's test in the same step: a stale copy of the file (or an unpinned edit) fails here."""
    import hashlib
    assert L["rev"] == PIN_REV
    assert hashlib.sha256(LAYOUT.read_bytes()).hexdigest() == PIN_SHA256
    assert L["travel"]["stroke_mm"] - 10.0 == PIN_DRIVER_STROKE_MM


def test_plank_matches_the_cut_list_and_camera_optics_are_named():
    pl = L["platform"]["plank"]
    assert pl["x1"] - pl["x0"] == 525.0 and pl["y1"] - pl["y0"] == 152.4            # 6 in rip (cut list)
    assert "UNCONFIRMED" in L["camera_assumption"]["status"]
    assert all(c["hfov_deg"] == L["camera_assumption"]["hfov_deg"] and c["image_px"] == L["camera_assumption"]["image_px"] for c in L["cameras"])
    assert "from x = 124" in L["rail"]["saddle_note"] and "160.8" in L["rail"]["saddle_note"]


def test_driver_stroke_and_reading_rule_are_written_in_the_file():
    assert L["travel"]["driver_stroke_mm"] == PIN_DRIVER_STROKE_MM == L["travel"]["stroke_mm"] - 10.0
    assert "home backoff" in L["travel"]["driver_stroke_note"] and L["travel"]["platform_centre_x"] == [134.2, 2750.0]
    assert "READ" in L["camera_assumption"]["reading_rule"] and "reaching, not for reading" in L["camera_assumption"]["reading_rule"]


def test_pi_box_and_both_dc_converter_envelopes_are_collision_boxes_on_the_carriage():
    """Carriage rev 5d: the arm's clearance to the Pi box and the 5 V converter (DDR-60G-5 or, with a Pi 5, RSD-60G-5) is checked by every run that uses carriage_boxes."""
    m = _loader()
    J = m.load()
    top = J["platform"]["top_above_table"]
    dx = m.BASE_TO_PAN_MM - J["platform"]["pan_axis_offset"]
    got = {tuple(round(v * 1000, 3) for v in b[1:]) for b in m.carriage_boxes(J)}
    q = J["platform"]["mast"]
    for r in (q["pi_box"], q["dc_converter"]["ddr_60g_5"], q["dc_converter"]["rsd_60g_5"]):
        want = (round(((r["x0"] + r["x1"]) / 2 + dx), 3), round((r["y0"] + r["y1"]) / 2, 3), round(r["z0"] - top, 3),
                round((r["x1"] - r["x0"]) / 2, 3), round((r["y1"] - r["y0"]) / 2, 3), round(r["z1"] - r["z0"], 3))
        assert want in got, r
    d = q["dc_converter"]["ddr_60g_5"]
    assert d["x0"] == -268.1 and (d["z0"], d["z1"]) == (195.0, 285.0)


def test_every_slot_is_reachable_by_radius_angle_and_travel_from_its_own_station():
    """EVERY slot (both ends, inner boards, the pools): its station is inside the driver's commandable range, its radius from the pan axis is inside the arm's window (kinematic 12425,
    executed 12398) and its pan angle is inside the +-100 deg of the executed legs less the base-yaw tolerance. Slots beyond the executed radius are flagged, never silently counted."""
    import math
    CS = L["captured_slots"]
    lo, hi = L["travel"]["commandable_pan_axis_x"]
    rmin, rmax = CS["arm_radius_window_mm"]
    ang_lim = CS["slot_angle_limit_deg"] - abs(L["platform"]["base_yaw_deg"])
    assert (rmin, rmax) == (170.0, 600.0) and CS["executed_max_radius_mm"] == 561.0
    for s in CS["slots"]:
        st = s["station_pan_x"]
        r = math.hypot(s["x"] - st, s["y"])
        ang = math.degrees(math.atan2(abs(s["y"]), s["x"] - st))
        assert lo - 1e-6 <= st <= hi + 1e-6, s
        assert rmin - 1e-6 <= r <= rmax + 1e-6, (s["board"], s["n"], round(r, 1))
        assert ang <= ang_lim + 1e-6, (s["board"], s["n"], round(ang, 1))
        assert s["z0_above_table"] == CS["slot_surface"]["z_above_table"] == 0.0               # the real slots sit on the table top, 20 mm below the board surface
        assert abs(s["radius_from_station_mm"] - r) < 0.11 and s["radius_inside_executed_window"] == (r <= CS["executed_max_radius_mm"]), s
        assert "executed_proven" not in s                                                  # the old formula flag is gone (audit 3 S5)
    only = CS["capacity"]["supply_if_only_inside_executed_radius_window"]
    assert len(only) == 2        # the supply without the 561..600 mm slots is recorded (below 64 means options A-D if they fail)


def test_carry_constants_come_from_the_file():
    CS = L["captured_slots"]
    assert CS["carry_base_above_plank_mm"] == 60.0 >= L["platform"]["servo_cradle"]["height_above_plank_max"] + 20.0
    assert CS["carry_ahead_m"] == [0.20, 0.25, 0.30, 0.35]


def test_loader_pool_option_gives_the_four_pool_slots_then_the_captures():
    m = _loader()
    J = m.load()
    g = m.graveyard_for(J, "R2B0", pool=True)
    assert len(g["graveyard_slots"]) == 4 + 15 and g["spare_per_colour"] == 2 and g["spare_pool"] is True
    assert len(m.graveyard_for(J, "R2B0", pool=False)["graveyard_slots"]) == 17 and "spare_pool" not in m.graveyard_for(J, "R2B0", pool=False)
    pool = sorted((s for s in J["captured_slots"]["slots"] if s["board"] == "R2POOL"), key=lambda s: s["n"])
    assert [s["n"] for s in pool] == [0, 1, 2, 3]
    assert [round(x[0] / 1e-3, 2) for x in g["graveyard_slots"][:4]] == [s["x"] for s in pool]


def test_far_limit_localization_is_a_named_physical_test_with_a_sim_result_inside_its_tolerance():
    t = L["camera_assumption"]["far_limit_localization_test"]
    assert L["camera_assumption"]["tiles_at_travel_limits"]["limit_hi"] == 0              # T2a/T2b stay loose (main, 2026-12-08)
    assert {"name", "procedure", "pass", "tolerance_status", "fallback", "sim_check", "sim_result"} <= set(t)
    assert "3 mm" in t["pass"] and "0.3 deg" in t["pass"] and "mount T2a and T2b" in t["fallback"] and t["tolerance_status"].startswith("confirmed by main 12-08") and "PRIMARY" in t["reference_roles"]
    for k, r in t["sim_result"]["rows"].items():
        assert min(r["corners_in_view_per_camera"]) >= 30, (k, r)                       # the rig matched 42 of 49; 30 is the physical pass floor
        assert r["platform_x_error_mm_p95"] <= 3.0 and r["platform_y_error_mm_p95"] <= 3.0 and r["rotation_error_deg_p95"] <= 0.3, (k, r)
    assert t["sim_result"]["platform_x"] == L["travel"]["platform_centre_x"][1]


def test_executed_status_comes_from_a_named_run_in_the_data_file_not_from_a_formula():
    """Audit 3 S5: a slot is 'passed'/'failed'/'not_run' only if its id is listed by a named run in hardware/simul_rail/executed_slots.json; 'pending' for every slot while the run has not landed."""
    D = json.loads((ROOT / "hardware/simul_rail/executed_slots.json").read_text())
    ids = {f"{s['board']}#{s['n']}": s for s in L["captured_slots"]["slots"]}
    assert len(ids) == 128 and D["run"] and D["run_on_layout_rev"] and len(D["run_on_layout_sha256"]) == 64
    assert set(D["passed"]) | set(D["failed"]) | set(D["not_run"]) <= set(ids)           # only real slot ids
    assert not (set(D["passed"]) & set(D["failed"])) and not (set(D["passed"]) & set(D["not_run"]))
    for sid, s in ids.items():
        want = "pending" if D["status"] == "pending" else next((k for k in ("passed", "failed", "not_run") if sid in D[k]), "pending")
        assert s["executed_status"] == want, sid
    if D["status"] == "pending":
        assert not (D["passed"] or D["failed"] or D["not_run"])
        assert all(s["executed_status"] == "pending" for s in ids.values())
    cp = L["captured_slots"]["capacity"]
    assert cp["executed_provenance"]["run"] == D["run"] and cp["executed_counts"]["pending" if D["status"] == "pending" else "passed"] > 0
    assert sum(cp["executed_counts"].values()) == 128


def test_servo_cradle_is_open_to_the_plank_and_the_carry_base_matches():
    """Audit 3 S4 (carriage option a): no pocket floor, the 39.6 mm servo rests on the plank, so its top is inside the 40 mm box and the 60 mm carry base keeps its 20 mm clearance."""
    cr = L["platform"]["servo_cradle"]
    h = cr["holes"]                                                      # the pocket facts live in the holes block next to the 'pocket' text
    assert h["pocket_floor_mm"] == 0.0 and h["servo_top_above_plank_mm"] == cr["servo_size"][2] == 39.6 and h["pocket"].startswith("OPEN TO THE PLANK")
    assert h["servo_top_above_plank_mm"] <= cr["height_above_plank_max"] == 40.0 and h["box_margin_mm"] == 0.4
    assert L["captured_slots"]["carry_base_above_plank_mm"] - cr["height_above_plank_max"] == 20.0


def test_cable_loop_and_bungee_post_have_positions_and_collision_boxes():
    """Audit 3 S10 (main: real parts get positions): carriage's placeholder envelope behind the Pi box is the design position, in the file and in the carriage box list (loop + post)."""
    n = L["platform"]["mast"]["cable_loop_and_bungee_post"]
    v = n["envelope"]
    assert n["in_collision_boxes"] is True and (v["x0"], v["x1"], v["y0"], v["y1"], v["z0"], v["z1"]) == (-360.0, -259.0, -100.0, 100.0, 0.0, 200.0)
    assert v["x1"] <= L["platform"]["mast"]["pi_box"]["x0"] + 1e-6 or v["x1"] <= -258.7 + 1e-6        # behind the Pi box rear face
    m = _loader()
    J = m.load()
    full = m.carriage_boxes(J)
    without = m.carriage_boxes(J, tuple(p for p in ("plank", "cradle", "mast", "head", "pi", "towers", "dc", "foot", "camera_bodies", "trucks")))
    loop = full[len(without):]
    assert len(full) == len(without) + 2 == 22 and len(loop) == 2
    dx = m.BASE_TO_PAN_MM - J["platform"]["pan_axis_offset"]
    for b in loop:
        assert abs(b[1] - ((v["x0"] + v["x1"]) / 2 + dx) * 1e-3) < 1e-9 and abs(b[2]) < 1e-9 and b[4] == 0.0505 and b[5] == 0.1


def test_lens_is_at_the_bottom_of_the_camera_bodies_and_the_lens_table_is_monotone():
    """Audit 3 S2: lens z 676 (not 700 inside the head plate); a wider lens or a taller mast; the table lists the lens height for 70.4 (C920), 78 and 81 deg."""
    ca, bodies = L["camera_assumption"], L["platform"]["mast"]["camera_bodies"]
    assert all(c["z_above_table"] == 676.0 == bodies["z0"] for c in L["cameras"]) and ca["lens_z_above_table"] == 676.0
    assert ca["min_hfov_deg_overall"] >= 88.0 and ca["mount_error_deg"] == 2.0
    assert ca["required_hfov_deg"] == math.ceil(ca["min_hfov_deg_overall_with_mount_error"]) and ca["required_hfov_deg"] > ca["min_hfov_deg_overall"] + 3 and ca["required_hfov_deg"] <= 100
    T = ca["lens_height_table"]["hfov_deg"]
    assert sorted(T, key=float) == ["70.4", "78", "81"]
    z = [T[k]["all_sets_min_lens_z_above_table_mm"] for k in ("70.4", "78", "81")]
    assert z[0] > z[1] > z[2] > 676.0                       # a narrower lens needs a taller mast
    assert all(T[k]["all_sets_min_lens_z_above_table_mm"] > T[k]["all_sets_min_lens_z_no_mount_error_mm"] for k in T)       # the +-2 deg mounting error costs mast height
    for k in T:
        assert T[k]["wood_war_admiral_44"]["min_lens_z_above_table_mm"] >= T[k]["kripner"]["min_lens_z_above_table_mm"]


def test_slots_near_a_board_edge_are_listed_and_the_finger_clearance_is_pending_with_reach10():
    """Audit 3 S12: 18 slots have a pad edge 5.0 mm from a board edge; the file lists them and states the clearance they need."""
    n = L["captured_slots"]["slots_near_a_board_edge"]
    assert n["count"] == len(n["ids"]) == 18 and n["gap_mm_min_any_slot"] == 5.0 and "finger half-thickness + 3 mm" in n["needed_clearance_mm"]
    assert n["needed_clearance_status"].startswith("PENDING")
    assert all(s in {f"{x['board']}#{x['n']}" for x in L["captured_slots"]["slots"]} for s in n["ids"])


def test_rev_label_and_result_record_rule():
    assert L["rev_label"] == f"rev {L['rev']}" and "sha256" in L["result_record_rule"]


def test_graveyard_for_refuses_an_unspecified_pool():
    m = _loader()
    with pytest.raises(ValueError):
        m.graveyard_for(m.load(), "R2B0")
