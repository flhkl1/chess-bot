"""The 42 mm rig's piece-set keys, the same names and values as `setup` in Jack's calib/ik_real_long.json (jack/overnight-1207), so one definition serves every rig42 sim test (#559): the board's WOODEN set (queen 81 mm,
king 73 mm; calib/piece_profiles_long.json) and the rule that every grip sits at least 5 mm above the piece's centre of mass. Without them a rig42 sim plans with the nov21 plastic set (queen 50 mm)."""
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
WOODEN = {"piece_profiles": str(ROOT / "calib" / "piece_profiles_long.json"), "grasp_min_above_com_mm": 5.0}
