"""hardware/simul_rail/layout_10ft_D.json: the canonical 10 ft option D geometry (#593). Pure JSON geometry, no MuJoCo.
Every check names what it protects; a failure here means the drawings, the sim and rail_stops.py would disagree."""
import importlib.util
import itertools
import json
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
    p = L["captured_slots"]["pitch"]
    return rect(s["x"], s["y"], p, p)


def test_rev_and_units():
    assert isinstance(L["rev"], int) and L["rev"] >= 1
    assert L["units"] == "mm" and L["changelog"] and any(f"rev {L['rev']}" in c for c in L["changelog"])
    assert (T["x1"] - T["x0"], T["width"]) == (3048.0, 1219.2)                 # 10 ft x 4 ft; a metres value here would be 3.048


def test_json_matches_generator():
    spec = importlib.util.spec_from_file_location("gen", ROOT / "hardware/simul_rail/tools/gen_layout_10ft_D.py")
    g = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(g)
    assert json.loads(json.dumps(g.build())) == L, "layout_10ft_D.json is stale: rerun hardware/simul_rail/tools/gen_layout_10ft_D.py"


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
    S = L["captured_slots"]
    per = {}
    for s in S["slots"]:
        per.setdefault(s["board"], []).append(s["n"])
    assert sorted(per) == sorted(b["id"] for b in L["boards"])
    for ids in per.values():
        assert sorted(ids) == list(range(S["per_board"]))


def test_cameras_are_the_option_c_pairs():
    cams = L["cameras"]
    assert len(cams) == 4
    assert {(c["platform_x"], abs(c["platform_y"]), c["z_above_table"]) for c in cams} == {(-365.0, 75.0, 700.0), (-215.0, 75.0, 700.0)}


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
            assert r["n_tiles"] >= 2 and r["corners"] >= 8, r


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
    g = m.graveyard_for(J, "R2B0")
    assert len(g["graveyard_slots"]) == 17 and all(0.1922 <= s[2] <= 2.778 and 0.6096 < s[1] < 1.2192 for s in g["graveyard_slots"])
    g1 = m.graveyard_for(J, "R1B3")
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
    assert len(cb) == 24 and Lb.carriage_boxes == ()
    plain = scene.build(Lb, with_pieces=False, arm="ext:140,150")
    withb = scene.build(Lb.with_(carriage_boxes=cb), with_pieces=False, arm="ext:140,150")
    mp, mw = (x[0] if isinstance(x, tuple) else x for x in (plain, withb))
    assert not [g for g in range(mp.ngeom) if (mujoco.mj_id2name(mp, mujoco.mjtObj.mjOBJ_GEOM, g) or "").startswith("r0_cb")]
    ids = [g for g in range(mw.ngeom) if (mujoco.mj_id2name(mw, mujoco.mjtObj.mjOBJ_GEOM, g) or "").startswith("r0_cb")]
    assert len(ids) == 24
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


def test_every_slot_is_inside_the_pan_range_from_its_station():
    """reach10's executed smoke (12-08): with the pan range +-110 deg a slot may lie at most tan(20 deg) x its lateral offset behind the pan axis. The slot's own station must satisfy it
    (the station is the pan axis x; lateral offset = |y|, the rail line is y = 0). A left-end slot behind the arm was UNREACHABLE_FROM_STATION in rev 1 to 3."""
    import math
    lim = L["platform"]["pan_limit_deg"] - abs(L["platform"]["base_yaw_deg"])        # the ONE named pan limit, less the base-yaw tolerance (the real mount sign is unknown)
    assert L["platform"]["pan_limit_deg"] == 105.0 and abs(L["platform"]["base_yaw_deg"]) == 2.5
    for s in L["captured_slots"]["slots"]:
        behind = s["station_pan_x"] - s["x"]
        assert behind <= math.tan(math.radians(lim - 90.0)) * abs(s["y"]) - 15.0 + 1e-6, s          # 15 mm = the generator's WEDGE_MARGIN


def test_slot_pad_pitch_seam_and_board1_overflow():
    """Audit 2 M14/M13: pad from the largest base in the sets used (+1), no pad on an OSB seam, board 1's overflow is the late captures only."""
    CS = L["captured_slots"]
    bases = {"fide_c02": 42.8, "dgt_plastic_95": 42.5, "wood_war_admiral_44": 44.0}
    assert CS["pitch"] == max(bases.values()) + 1.0 + 12.0
    for s in CS["slots"]:
        assert s["pad_mm"] == CS["pitch"] - 12.0 >= max(bases.values()) + 1.0 - 1e-9
        for seam in L["rail"]["seams_x"]:
            assert abs(s["x"] - seam) >= s["pad_mm"] / 2 + 3.0 - 1e-6, (s["board"], s["n"], seam)
    ov = CS["overflow_to_far_end"]
    far = sorted(s["n"] for s in CS["slots"] if s["board"] == "R1B1" and s["x"] > L["table"]["x1"] / 2)
    assert far == list(range(ov["from_n"], CS["per_board"])) and ov["count"] == len(far) and 1700 <= ov["carriage_trip_mm"] <= 1900
    assert "1.8 m" in CS["slot_note"] and "spare-queen pool" in CS["slot_note"]


def test_camera_min_hfov_is_recomputed_and_stated_per_set():
    """Audit 2 B4: coverage at each set's REAL king height. The file states the minimum horizontal FOV per set and overall; recompute it, and show that one degree less fails."""
    m = importlib.util.module_from_spec(importlib.util.spec_from_file_location("camcheck2", ROOT / "hardware/simul_rail/tools/check_layout_10ft_D_cameras.py"))
    m.__spec__.loader.exec_module(m)
    CA = L["camera_assumption"]
    over = CA["min_hfov_deg_overall"]
    assert over == max(v["min_hfov_deg"] for v in CA["min_hfov_deg_by_set"].values())
    for name, v in CA["min_hfov_deg_by_set"].items():
        bs = [b for b in L["boards"] if b["id"] in v["boards"]]
        assert m.min_hfov_deg(L, v["king_mm"], bs) == v["min_hfov_deg"], name
        assert not all(m._board_ok(L, v["min_hfov_deg"] - 1.0, b, v["king_mm"], L["platform"]["pan_axis_offset"], *L["travel"]["platform_centre_x"]) for b in bs), name
    assert CA["min_hfov_deg_by_set"]["wood_war_admiral_44"]["king_mm"] == 112.0 and "NOT enough" in CA["reading_rule"]


def test_statics_and_trucks_clear_the_plank_and_the_boards():
    """Audit 2 B2/M9 (carriage rev 5f numbers): the belt anchor posts stay at least 2 mm under the thinnest-case plank underside (43.5) at both stops; the trucks' outer wall bottom (z 22) clears a board top
    (20) by 2 mm and the wall stays off the board edge in y (NEAR 78)."""
    P = L["platform"]
    under = P["top_above_table"] - max(P["plank"]["thickness_range"])
    assert under == 43.5
    for xp in L["travel"]["platform_centre_x"]:
        for x in P["belt_anchor_posts"]["x_centres"]:
            on_plank = P["plank"]["x0"] + xp - 1e-6 <= x <= P["plank"]["x1"] + xp + 1e-6
            assert (not on_plank) or P["belt_anchor_posts"]["z"][1] <= under - 2.0 + 1e-9, (xp, x)
    w = P["truck_outer_walls"]
    for b in L["boards"]:
        assert w["z"][0] >= b["top_z_above_table"] + 2.0 and w["abs_y"][1] + 3.0 <= min(abs(b["y_near"]), abs(b["y_far"])), b["id"]
    assert w["z"][1] == 42.0 and P["belt_anchor_posts"]["z"] == [0.0, 41.0]


def test_driver_range_and_base_yaw_come_from_the_file():
    T = L["travel"]
    assert T["driver"] == {"home_backoff_mm": 10.0, "far_soft_margin_mm": 20.0, "near_soft_margin_mm": 0.0, "note": T["driver"]["note"]}
    assert T["commandable_platform_centre_x"] == [T["platform_centre_x"][0] + 10.0, T["platform_centre_x"][1] - 20.0]
    assert T["commandable_pan_axis_x"] == [T["pan_axis_x"][0] + 10.0, T["pan_axis_x"][1] - 20.0]
    assert L["platform"]["base_yaw_deg"] == -2.5 and "UNKNOWN" in L["platform"]["base_yaw_note"]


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
PIN_REV = 11
PIN_SHA256 = "abed63f5c10ac37093ddb1797b6240dc6ad7f2bc61ff2a0ef571ddb66a5d306d"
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


def test_every_slot_is_reachable_by_radius_wedge_and_travel_from_its_own_station():
    """Rev 11 (reach10 12386/12387/12397): EVERY slot, at both ends and on the inner boards, lies inside the arm's measured [min + margin, max - margin] radius window from the pan axis
    at ITS OWN station, inside the pan wedge, and its station inside the pan-axis travel. (Rev 10's first left-end row at |y| 112.4 was 112 mm from the axis: inside the minimum radius.)"""
    import math
    CS = L["captured_slots"]
    lo, hi = L["travel"]["pan_axis_x"]
    win = CS["arm_radius_window_mm"]                    # None while reach10 re-measures it: the radius check is then skipped, loudly (radius_window_status)
    assert win is not None or "PENDING" in CS["radius_window_status"]
    rmin, rmax = win if win else (0.0, 1e9)
    m = CS["radius_margin_mm"]
    tanw = math.tan(math.radians(L["platform"]["pan_limit_deg"] - abs(L["platform"]["base_yaw_deg"]) - 90.0))
    for s in CS["slots"]:
        st = s["station_pan_x"]
        r = math.hypot(s["x"] - st, s["y"])
        assert lo - 1e-6 <= st <= hi + 1e-6, s
        assert rmin + m - 1e-6 <= r <= rmax - m + 1e-6, (s["board"], s["n"], round(r, 1))
        assert s["x"] >= st - tanw * abs(s["y"]) + 15.0 - 1e-6, (s["board"], s["n"])           # inside the pan wedge, with the 15 mm margin
        assert s["z0_above_table"] == CS["slot_surface"]["z_above_table"] == 0.0               # the real slots sit on the table top, 20 mm below the board surface
        assert abs(s["radius_from_station_mm"] - r) < 0.11


def test_carry_constants_come_from_the_file():
    CS = L["captured_slots"]
    assert CS["carry_base_above_plank_mm"] == 60.0 >= L["platform"]["servo_cradle"]["height_above_plank_max"] + 20.0
    assert CS["carry_ahead_m"] == [0.20, 0.25, 0.30, 0.35]
