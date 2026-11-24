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


def test_a_clean_row_that_slipped_or_leaned_too_much_is_not_stable():
    good = dict(ok=True, diag={"a": dict(slip_mm=3.0, tilt_max=4.0), "b": dict(slip_mm=2.7, tilt_max=4.1)})
    slipped = dict(ok=True, diag={"a": dict(slip_mm=21.6, tilt_max=4.0)})
    leaned = dict(ok=True, diag={"a": dict(slip_mm=1.0, tilt_max=28.2)})
    assert row_stable(good) and not row_stable(slipped) and not row_stable(leaned) and row_stable(dict(ok=True))


def test_the_table_band_excludes_unstable_holds():
    h = [10, 11, 12, 13]
    rows = {"0": [dict(offset_mm=0.0, height_mm=x, ok=True, dirs={}, diag={"a": dict(slip_mm=(30.0 if x == 11 else 2.0), tilt_max=3.0)}) for x in h]}
    e = entry_from_result(dict(set="s", type="pawn", piece="p", where="centre", per_yaw=rows))
    assert (e["lo_mm"], e["hi_mm"]) == (12, 13)


def test_a_hold_already_tilted_after_the_lift_is_not_stable_and_creep_alone_is_only_reported():
    ok = dict(slip_mm=2.0, tilt_max=5.0, tilt_lift=4.0, slip_rate_mm_s=0.0)
    assert row_stable(dict(ok=True, diag={"a": ok}))
    assert not row_stable(dict(ok=True, diag={"a": dict(ok, tilt_lift=12.5)}))
    assert row_stable(dict(ok=True, diag={"a": dict(ok, slip_rate_mm_s=0.8)}))          # IK_NOSLIP=0 creep artifact (#260): reported, not gating
