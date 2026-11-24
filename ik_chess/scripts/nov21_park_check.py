"""Parked-pose clearance on the nov21 rig (stock arm, home_q_deg from calib/ik_real.json: wrist roll -80.5): the jaws, wrist, camera/housing (IK_WRIST_HW=1 adds the long-arm kit's housing)
against the table (floor plane), the board, the pieces, the clock and trays: parked, along leave-home and back, minimum clearance per pair. Dry run only.
python nov21_park_check.py"""
import json, sys
from pathlib import Path
import chess, numpy as np
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ik_chess")); sys.path.insert(0, str(ROOT / "src"))
from real.config import Config
from real.session import DRY, Session
from real.boardlayout import load_model

cfg = Config.load(str(ROOT / "calib" / "ik_real.json"))
cfg.setup = dict(cfg.setup); cfg.setup["piece_profiles"] = str(ROOT / "calib" / "piece_profiles.json")
cfg.board_model = str(ROOT / "calib" / "board_model.json")
s = Session(cfg, load_model(cfg.board_model), DRY, out=lambda *a, **k: None)
tw, mo = s.twin, s.twin.mo
home = np.asarray(s.home, float)
print("home q (deg):", np.round(np.degrees(home), 1).tolist())
board = chess.Board()
tw._begin(home.copy(), board)


def clr(q):
    d, who = mo.cl.min_dist(np.asarray(q, float), None, None, detail=True)
    fl = mo.cl.floor_clear(mo.cl.pd) if mo.cl.floor_g else 1.0
    return d, who, fl


d, who, fl = clr(home)
print(f"PARKED: min clearance {d*1000:.1f} mm {who}; distal geoms to the floor {fl*1000:.1f} mm")
rows = {}
for name, plan in (("leave home", tw.plan_leave_home(home.copy(), board)), ("go home from ready", tw.plan_go_home(s.ready.copy() if hasattr(s, "ready") else home.copy(), board)),
                   ("ready -> home -> ready (go_home from a hover)", None)):
    if plan is None:
        continue
    traj = np.asarray(plan.traj)
    worst, wwho, wfl, wi = 1.0, None, 1.0, 0
    for i in range(0, len(traj), 3):
        d, who, fl = clr(traj[i])
        if d < worst:
            worst, wwho, wi = d, who, i
        wfl = min(wfl, fl)
    print(f"{name}: ok={plan.ok} {plan.why} ticks={len(traj)}; min clearance {worst*1000:.1f} mm at tick {wi} {wwho}; min distal-to-floor {wfl*1000:.1f} mm")
