"""The measured sim grasp-height table (simtest/band_table.py, assets/sim_grasp_heights.json). Pure Python, no MuJoCo."""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from simtest.band_table import entry_from_result, merge_results, row_stable, widest_run  # noqa: E402


def _res(rows_by_yaw, where="centre"):
    return dict(set="s", type="pawn", piece="w_P_3", where=where,
                per_yaw={y: [dict(offset_mm=0.0, height_mm=h, ok=ok, dirs={}) for h, ok in rows] for y, rows in rows_by_yaw.items()})


def test_widest_run_picks_the_widest_clean_stretch():
    assert widest_run([1, 2, 3, 4, 5, 6, 7], [1, 0, 1, 1, 1, 0, 1]) == (3, 5)
    assert widest_run([1, 2, 3], [0, 0, 0]) is None


def test_a_height_counts_only_if_clean_at_every_yaw():
    h = [10, 11, 12, 13, 14]
    r = _res({"0": list(zip(h, [1, 1, 1, 1, 0])), "rand": list(zip(h, [0, 1, 1, 1, 1]))})
    e = entry_from_result(r)
    assert (e["lo_mm"], e["hi_mm"]) == (11, 13) and e["height_mm"] == 12.0 and e["width_mm"] == 2.0


def test_a_window_under_4_mm_is_flagged_not_widened_or_dropped():
    h = [10, 11, 12, 13, 14, 15]
    e = entry_from_result(_res({"0": list(zip(h, [0, 1, 1, 1, 0, 0]))}))
    assert e["flagged"] and e["height_mm"] == 12.0 and "4" in e["reason"]


def test_a_wide_window_is_not_flagged():
    h = list(range(10, 20))
    e = entry_from_result(_res({"0": [(x, 4 <= x - 8 <= 8) for x in h]}))
    assert not e["flagged"] and e["width_mm"] >= 4.0


def test_no_clean_height_gives_a_flagged_empty_entry():
    e = entry_from_result(_res({"0": [(10, False), (11, False)]}))
    assert e["height_mm"] is None and e["flagged"]


def test_sweeps_of_different_ranges_are_pooled_before_the_widest_run_is_taken():
    a = _res({"0": list(zip([10, 11, 12], [0, 1, 1]))})
    b = _res({"0": list(zip([12, 13, 14, 15], [1, 1, 1, 0]))})
    e = entry_from_result(merge_results([a, b]))
    assert (e["lo_mm"], e["hi_mm"]) == (11, 14)


def test_a_repeated_height_keeps_the_pessimistic_row():
    a = _res({"0": [(12, True), (13, True)]})
    b = _res({"0": [(12, False), (13, True)]})
    e = entry_from_result(merge_results([a, b]))
    assert (e["lo_mm"], e["hi_mm"]) == (13, 13)


def test_a_clean_row_that_slipped_or_rotated_in_the_jaws_is_not_stable():
    good = dict(ok=True, diag={"a": dict(slip_mm=3.0, rot_max_deg=1.0), "b": dict(slip_mm=2.7, rot_max_deg=1.2)})
    slipped = dict(ok=True, diag={"a": dict(slip_mm=21.6, rot_max_deg=1.0)})
    rotated = dict(ok=True, diag={"a": dict(slip_mm=1.0, rot_max_deg=9.0)})
    assert row_stable(good) and not row_stable(slipped) and not row_stable(rotated) and row_stable(dict(ok=True))


def test_the_table_band_excludes_unstable_holds():
    h = [10, 11, 12, 13]
    rows = {"0": [dict(offset_mm=0.0, height_mm=x, ok=True, dirs={}, diag={"a": dict(slip_mm=(30.0 if x == 11 else 2.0), rot_max_deg=3.0)}) for x in h]}
    e = entry_from_result(dict(set="s", type="pawn", piece="p", where="centre", per_yaw=rows))
    assert (e["lo_mm"], e["hi_mm"]) == (12, 13)


def test_world_tilt_and_creep_are_reported_not_gating_a_tilted_approach_is_a_good_hold():
    knight = dict(slip_mm=0.7, rot_max_deg=1.5, tilt_max=13.6, tilt_lift=12.6, slip_rate_mm_s=0.8)          # carriage-sw's cell: 15 deg approach, 12.6 deg world tilt after the lift
    assert row_stable(dict(ok=True, diag={"a": knight}))


def test_a_crown_or_ball_head_grip_is_a_sim_only_candidate_needing_a_real_check():
    from simtest.band_table import needs_real_check
    assert needs_real_check("polyhaven_staunton", "pawn", 30.0)          # pad ~24 mm of a 33.9 mm pawn: the ball head
    assert not needs_real_check("polyhaven_staunton", "pawn", 12.9)      # collar


def test_without_a_stable_height_the_best_effort_is_flagged_never_a_pass():
    diag = lambda rot: {"a": dict(slip_mm=3.0, rot_max_deg=rot)}          # noqa: E731
    rows = {"150": [dict(offset_mm=0.0, height_mm=h, ok=True, dirs={}, diag=diag(r)) for h, r in ((10, 12.0), (12, 6.3), (14, 9.0))],
            "210": [dict(offset_mm=0.0, height_mm=h, ok=True, dirs={}, diag=diag(r)) for h, r in ((10, 11.0), (12, 5.3), (14, 8.0))]}
    e = entry_from_result(dict(set="s", type="pawn", piece="p", where="centre", per_yaw=rows))
    assert e["height_mm"] == 12.0 and e["flagged"] and e["stable"] is False and "best effort" in e["reason"] and "6.3" in e["reason"]
    rows["150"][1]["ok"] = False
    e2 = entry_from_result(dict(set="s", type="pawn", piece="p", where="centre", per_yaw=rows))
    assert e2["height_mm"] == 14.0 and e2["stable"] is False          # the 12 mm height loses a heading: the next best that holds everywhere


def test_a_measured_set_name_with_a_hash_maps_to_the_measured_table_section():
    from ik_chess.grasp_height import table_key
    assert table_key("measured_36b2d027", 0.3) == "measured" and table_key("measured_36b2d027", 0.8) == "measured@mu0.8" and table_key("kripner", 0.3) == "kripner"


def _rows(spec):
    """spec: [(height, headings, rot)] -> per_height rows."""
    return [dict(height_mm=h, clean=False, headings=c, slip_mm=3.0, rot_deg=r) for h, c, r in spec]


def test_a_best_effort_height_is_never_next_to_a_height_that_drops_the_piece():
    """#217 / test_twin: the lone best tilt (14 mm, 10 deg) sat one millimetre below 15 mm, a cliff in the extended-arm twin; the neighbours within 1 mm must count."""
    from simtest.band_table import best_effort_index
    rows = _rows([(11, "IIoooo", 12.3), (12, "IIoooo", 11.0), (13, "IIoooo", 10.5), (14, "IIoooo", 10.2), (15, "IIooXo", 22.1)])
    holds = [k for k, p in enumerate(rows) if "X" not in p["headings"]]
    assert rows[best_effort_index(rows, holds)]["height_mm"] != 14          # 14 has the best own tilt but its 15 mm neighbour fails
    assert rows[best_effort_index(rows, holds)]["height_mm"] == 13


def test_a_best_effort_height_ranks_by_its_worst_neighbour_within_one_mm():
    from simtest.band_table import best_effort_index
    rows = _rows([(11, "IIoooo", 12.3), (14, "IIoooo", 10.2), (15, "IIoooo", 22.1)])          # 15 holds but tilts 22 deg: 14 is penalised by it, 11 (no neighbour within 1 mm) wins
    assert rows[best_effort_index(rows, [0, 1, 2])]["height_mm"] == 11


def test_refine_entry_folds_finer_rows_in_and_reselects():
    from simtest.band_table import refine_entry
    coarse = dict(per_yaw={"150": [dict(offset_mm=0.0, height_mm=h, ok=True, dirs={}, diag={"a": dict(slip_mm=3.0, rot_max_deg=r)}) for h, r in ((11, 12.3), (14, 10.2), (15, 22.1))]}, set="s", type="pawn", piece="p", where="centre")
    e = entry_from_result(coarse)
    assert e["height_mm"] == 11.0
    fine = dict(coarse, per_yaw={"150": [dict(offset_mm=0.0, height_mm=h, ok=True, dirs={}, diag={"a": dict(slip_mm=3.0, rot_max_deg=r)}) for h, r in ((12, 10.9), (13, 10.4))]})
    e2 = refine_entry(e, fine)
    assert [p["height_mm"] for p in e2["per_height"]] == [11, 12, 13, 14, 15] and e2["height_mm"] == 13.0


def test_a_height_where_the_piece_swings_far_out_of_the_jaws_is_not_a_best_effort():
    """Polyhaven knight 16 mm 'held' at the one reachable heading while the piece swung 91 deg (and pressed 1.4 mm into the board): not held, so no entry (the chooser's height stays)."""
    from simtest.band_table import _entry_from_rows
    rows = _rows([(12, "IIIoII", 105.2), (16, "IIIoII", 90.6), (20, "IIXooX", 97.3)])
    e = _entry_from_rows(rows, 6, "p", "centre")
    assert e["height_mm"] is None and e["flagged"]
    rows[1]["rot_deg"] = 30.0
    assert _entry_from_rows(rows, 6, "p", "centre")["height_mm"] == 16


def test_a_height_that_makes_planning_far_slower_is_flagged_and_never_picked():
    """#217: the kripner pawn at TCP 8 mm needed ~24k IK solves per pawn (200x the other heights). Such a height is flagged and excluded from windows and best efforts; older rows without a count are untouched."""
    from simtest.band_table import _entry_from_rows, plan_flag_rows
    rows = _rows([(8, "IIoooo", 5.0), (11, "IIoooo", 9.0), (14, "IIoooo", 10.0), (17, "IIoooo", 11.0)])
    for p, n in zip(rows, (24000, 120, 110, 100)):
        p["ik_solves"] = n
    assert [p["plan_flag"] for p in plan_flag_rows(rows)] == [True, False, False, False]
    assert _entry_from_rows(rows, 6, "p", "centre")["height_mm"] != 8
    assert not any(p["plan_flag"] for p in plan_flag_rows(_rows([(8, "IIoooo", 5.0), (11, "IIoooo", 9.0)])))


def test_best_effort_avoids_high_slip_rows():
    from simtest.band_table import _entry_from_rows
    rows = _rows([(8, "IIoooo", 12.0), (11, "IIoooo", 12.5)])
    rows[0]["slip_mm"] = 20.9
    assert _entry_from_rows(rows, 6, "p", "centre")["height_mm"] == 11


def test_a_height_where_the_retreat_drags_the_released_piece_is_never_picked():
    """Queen c2->b1 at 30 mm with stiff pads: the retreat moved the released queen 9.62 mm (main's 46 mm: 1.45 mm). Limit 1 mm, the one of test_retreat_keeps_released_piece (#372)."""
    from simtest.band_table import _entry_from_rows, row_stable
    assert not row_stable(dict(diag={"a": dict(slip_mm=1.0, rot_max_deg=1.0, retreat_move_mm=9.62)}))
    assert row_stable(dict(diag={"a": dict(slip_mm=1.0, rot_max_deg=1.0, retreat_move_mm=0.4)}))
    rows = _rows([(30, "IIoooo", 3.0), (40, "IIoooo", 6.0)])
    rows[0]["retreat_move_mm"] = 9.62
    assert _entry_from_rows(rows, 6, "p", "centre")["height_mm"] == 40
