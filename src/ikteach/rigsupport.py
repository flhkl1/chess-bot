"""Helpers for games played on the team's REAL rig layout (nov21: stock SO-101, 27.25 mm folding board, measured pieces):
the Layout names a piece set that exists only in the process that registered the measured profiles, so every tool that rebuilds the scene from a
trace (exporter, touch metrics, arbiter) must register the same profiles first; and the exported joint values are converted to the real
robot's LeRobot degrees with the repo's own `real.driver.Units` (calibration of the robot `New` plus the fitted joint offsets).
"""
from __future__ import annotations

import json
from pathlib import Path


def register_for(prefix) -> None:
    """If the game's provenance names measured piece profiles, register them (idempotent) before the scene is rebuilt."""
    pf = Path(str(prefix) + "_perturb.json")
    if not pf.exists():
        return
    prof = (json.load(open(pf)).get("rig") or {}).get("piece_profiles")
    if prof:
        from ik_chess.geometry import register_piece_profiles
        register_piece_profiles(prof)


def units_for(rig_root: Path):
    """real.driver.Units for the rig checkout (`calib/ik_real.json` names the robot id; `calib/lerobot/robots/so_follower/<id>.json` is its calibration)."""
    import sys
    for p in (rig_root / "ik_chess", rig_root / "src"):
        if str(p) not in sys.path:
            sys.path.insert(0, str(p))
    from real.driver import Units
    cfg = json.load(open(rig_root / "calib" / "ik_real.json"))
    cal = rig_root / "calib" / "lerobot" / "robots" / "so_follower" / f"{cfg['robot_id']}.json"
    load = lambda p: {k: v for k, v in json.loads(Path(p).read_text()).items() if not k.startswith("_")}  # noqa: E731
    res = rig_root / "calib" / "joint_residual_deg.json"
    from arm import mapping as J
    return Units(load(cal), load(J.CALIB_PATH), json.loads(res.read_text()) if res.exists() else None, cfg.get("gripper_map", "raw"))
