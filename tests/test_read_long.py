"""read_long: the read-only joint readout of the long follower (pure part only; no hardware)."""
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src" / "robot" / "arms" / "leader_stock")]
import mock_bus as B  # noqa: E402
import read_long as R  # noqa: E402
import teleop_long as T  # noqa: E402

FOL = B.long_follower_calibration(-60.0)


def regs_from(cal, torque=0):
    return {"Torque_Enable": {m: torque for m in T.MOTORS}, "Homing_Offset": {m: cal[m]["homing_offset"] for m in T.MOTORS},
            "Min_Position_Limit": {m: cal[m]["range_min"] for m in T.MOTORS}, "Max_Position_Limit": {m: cal[m]["range_max"] for m in T.MOTORS}}


def test_registers_matching_the_file_read_ok_and_the_post_sits_at_minus_60():
    rs = {r["joint"]: r for r in R.rows(FOL, regs_from(FOL), {m: 2048 for m in T.MOTORS})}
    assert all(not r["mismatch"] for r in rs.values())
    assert rs["shoulder_lift"]["range_mid_deg"][0] == pytest.approx(-60.0, abs=0.1)        # range_min = the spring post
    assert rs["elbow_flex"]["mid_deg"] == 0.0                                               # raw 2048 = the middle pose


def test_a_register_that_differs_from_the_file_is_flagged():
    regs = regs_from(FOL)
    regs["Min_Position_Limit"]["shoulder_lift"] -= 50                                      # e.g. the servo still holds another arm's limits
    rs = {r["joint"]: r for r in R.rows(FOL, regs, {m: 2048 for m in T.MOTORS})}
    assert rs["shoulder_lift"]["mismatch"] == ["Min_Position_Limit"] and not rs["elbow_flex"]["mismatch"]


def test_lerobot_degrees_match_the_wrapper_frame():
    c = FOL["shoulder_lift"]
    mid = 0.5 * (c["range_min"] + c["range_max"])
    assert R.lerobot_deg(mid, c) == 0.0 and R.lerobot_deg(mid + 4095 / 360, c) == pytest.approx(1.0)
    g = FOL["gripper"]
    assert R.lerobot_deg(g["range_min"], dict(g, _gripper=True)) == 0.0 and R.lerobot_deg(g["range_max"], dict(g, _gripper=True)) == 100.0


def test_without_a_calibration_file_only_registers_are_read():
    r = R.rows({}, regs_from(FOL), {m: 2100 for m in T.MOTORS})[1]
    assert r["mismatch"] == [] and r["lerobot_deg"] != r["lerobot_deg"] and r["mid_deg"] == pytest.approx(52 * 360 / 4096)
