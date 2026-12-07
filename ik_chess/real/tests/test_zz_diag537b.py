"""TEMPORARY (#537): the 13 recorded go-homes on the ruler-corrected board model (top 57.5 mm) with the rig's home_floor sag (sag0 -7.6, sag 8.0 mm), default 12 mm sag, and the old path (floor off)."""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import json
import chess, numpy as np
import pytest
import ik_chess.motion as M
from real.config import Config
from real.session import DRY, Session
from real.boardlayout import load_model
from real.tests.test_go_home_clears_placed_piece import DATA, HERE, _Arm, _column_clearance, HOPS


@pytest.mark.parametrize("mode", ["rig_sag", "default_sag", "old_path"])
def test_diag(tmp_path, mode):
    prof = tmp_path / "p.json"
    prof.write_text(json.dumps({"measured": DATA["profiles"]}))
    cfg = dict(DATA["config"])
    cfg["setup"] = dict(cfg["setup"], piece_profiles=str(prof))
    if mode == "rig_sag":
        cfg["setup"]["home_floor"] = {"sag_mm": 8.0, "sag0_mm": -7.6}
    for k in ("workspace_xy_m", "workspace_z_m", "joint_speed_dps"):
        cfg[k] = tuple(cfg[k])
    bmf = HERE / "data" / "board_model_long42_ruler.json"
    cfg["board_model"] = str(bmf)
    s = Session(Config(**cfg), load_model(str(bmf)), DRY, out=lambda *a, **k: None)
    top = json.loads(bmf.read_text())["top_surface_z_mm"] / 1000.0
    arm = _Arm()
    mo = s.twin.mo
    logs = []
    mo.log = lambda *a, **k: logs.append(" ".join(str(x) for x in a))
    M.HOME_FLOOR = mode != "old_path"
    met, worst = 0, 9.0
    for hop in HOPS:
        q0 = np.asarray(DATA["hops"][hop]["q_start"], float)
        logs.clear()
        plan = s.twin.plan_go_home(q0, chess.Board(None))
        pawn_xy = arm.points(q0[:5])[1][:2]
        r = float(np.hypot(*(np.asarray(pawn_xy) - np.asarray(mo.kin.pan_xy))))
        rig = (-7.6 + 8.0 * (r / 0.436) ** 2) / 1000.0
        res = []
        for sag in (0.0, 0.006, 0.013, rig):
            clr = 9.0
            for q in plan.traj:
                P, _ = arm.points(np.asarray(q, float)[:5])
                clr = min(clr, _column_clearance(P - np.array([0, 0, sag]), pawn_xy, 0.012, top, top + 0.042))
            res.append(round(1000 * clr, 1))
        lg = next((l for l in logs if "go_home: candidate" in l or "WARNING" in l), "")
        ok_floor = mode != "old_path" and "WARNING" not in lg and "go_home: candidate" in lg
        met += ok_floor
        worst = min(worst, res[3])
        print(f"B537 {mode} {hop} ok={plan.ok} floor_met={ok_floor} clr_mm(sag 0/6/13/rig {1000*rig:.1f})={res} | {lg[:200]}", flush=True)
    print(f"B537SUM {mode}: floor met {met}/{len(HOPS)}, min pawn clearance at the rig-fit sag {worst} mm", flush=True)
    M.HOME_FLOOR = True
