"""The measured sim grasp-height table (simtest/band_table.py, assets/sim_grasp_heights.json). Pure Python, no MuJoCo."""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from simtest.band_table import entry_from_result, widest_run  # noqa: E402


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
