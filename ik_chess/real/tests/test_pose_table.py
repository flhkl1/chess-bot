"""The fast mover's grasp-pose table (calib/fastmove_poses_long.json, #578): one square rebuilt from scratch must equal its entry."""
import json
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
TABLE = ROOT / "calib" / "fastmove_poses_long.json"
pytestmark = pytest.mark.skipif(not TABLE.exists(), reason="needs the long rig's pose table")


def test_the_d8_entry_is_what_the_full_planner_finds():
    import os
    from real import pose_table
    FM, cfg, tw = pose_table._twin()
    try:
        got = pose_table.build_square(tw, cfg, FM, "d8", only=("0",))
    finally:
        FM.set_speeds(None)
    want = {"0": json.loads(TABLE.read_text())["poses"]["d8"]["0"]}
    assert got == want, f"rebuild {got} != table {want}: run `python -m real.pose_table build` and merge"
