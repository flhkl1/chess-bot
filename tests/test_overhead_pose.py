"""overhead_pose: whole board + border in frame, Kripner-like view for his board, pixel and margin rules (no arm: fast)."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "pieces" / "camera"))
from overhead_pose import default_board_model, overhead_pose  # noqa: E402


def test_kripner_board_stays_near_his_view():
    o = overhead_pose(default_board_model(30.9, 12.0, arm="short", base_dist_mm=114 - 38.8), arm=None)
    assert o["checks"]["whole_board_in_frame"] and o["checks"]["tops_in_frame"]
    assert abs(o["elev_board_centre_deg"] - 57.2) < 6 and abs(o["azimuth_offset_deg"] - 29.3) < 12
    assert o["metrics"]["px_min"] >= 40


def test_big_board_wide_border_fits_with_margin():
    o = overhead_pose(default_board_model(57, 50, arm="long"), arm=None)
    assert o["checks"]["whole_board_in_frame"] and o["metrics"]["margin_frac"] >= 0.05 - 1e-6
    assert o["metrics"]["px_min"] >= 39


def test_wider_border_never_moves_camera_closer():
    a = overhead_pose(default_board_model(45, 10, arm="extended"), arm=None)
    b = overhead_pose(default_board_model(45, 50, arm="extended"), arm=None)
    assert b["eye_mm"][2] >= a["eye_mm"][2] - 5
