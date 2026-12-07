"""TEMPORARY (#537): the 13 recorded go-homes planned on the ruler-corrected board model (top 57.5 mm), main's path (floor off) and the port (floor on)."""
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


@pytest.mark.parametrize("model", ["ruler", "pre"])
def test_diag(tmp_path, model):
    prof = tmp_path / "p.json"
    prof.write_text(json.dumps({"measured": DATA["profiles"]}))
    cfg = dict(DATA["config"])
    cfg["setup"] = dict(cfg["setup"], piece_profiles=str(prof))
    for k in ("workspace_xy_m", "workspace_z_m", "joint_speed_dps"):
        cfg[k] = tuple(cfg[k])
    bmf = HERE / "data" / ("board_model_long42_ruler.json" if model == "ruler" else "board_model_long42.json")
    cfg["board_model"] = str(bmf)
    s = Session(Config(**cfg), load_model(str(bmf)), DRY, out=lambda *a, **k: None)
    top = json.loads(bmf.read_text())["top_surface_z_mm"] / 1000.0
    arm = _Arm()
    logs = []
    s.twin.mo.log = lambda *a, **k: logs.append(" ".join(str(x) for x in a))
    for flag, nm in ((False, "MAIN"), (True, "PORT")):
        M.HOME_FLOOR = flag
        for hop in HOPS:
            q0 = np.asarray(DATA["hops"][hop]["q_start"], float)
            logs.clear()
            plan = s.twin.plan_go_home(q0, chess.Board(None))
            pawn_xy = arm.points(q0[:5])[1][:2]
            res = []
            for sag in (0.0, 0.006, 0.013, 0.024):
                clr = 9.0
                for q in plan.traj:
                    P, _ = arm.points(np.asarray(q, float)[:5])
                    clr = min(clr, _column_clearance(P - np.array([0, 0, sag]), pawn_xy, 0.012, top, top + 0.042))
                res.append(round(1000 * clr, 1))
            lg = next((l for l in logs if "go_home: candidate" in l or "WARNING" in l), "")
            print(f"B537 {model} {nm} {hop} ok={plan.ok} clr_mm(sag 0/6/13/24)={res} | {lg[:230]}", flush=True)
    M.HOME_FLOOR = True
