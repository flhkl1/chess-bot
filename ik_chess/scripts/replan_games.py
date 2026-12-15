"""Re-plan the team's real games (robot = Black) on the housed stock-rig twin and measure each move the same way on ANY tree.

usage: replan_games.py TREE GAME OUT.json [SAN,SAN]      TREE = a checkout (ours, or the nov21-old tree); GAME in game1 ruy scandinavian qga
The measurement is independent of the planner under test: after each plan, the world is put back to the position before the move
and the plan's ticks are replayed through MuJoCo kinematics: distances (mm) of the wrist-camera housing to the arm's own links,
to the pieces (the pieces being moved excluded) and to the board; of the whole arm to the same pieces; wrist roll (deg); plan success,
duration. The config is the TREE's own calib/ik_real.json with its measured board model and hand-eye (the team's rig)."""
import json
import os
import sys
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "osmesa")
tree, game, out = Path(sys.argv[1]).resolve(), sys.argv[2], sys.argv[3]
sys.path.insert(0, str(tree / "ik_chess")); sys.path.insert(0, str(tree / "src"))
import chess  # noqa: E402
import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from real.boardlayout import load_model  # noqa: E402
from real.config import Config  # noqa: E402
from real.session import DRY, Session  # noqa: E402

GAMES = {   # (human, robot) SAN pairs; the robot is Black
    "game1": "Nf3 g6 d4 Bg7 c4 Nf6 Nc3 O-O",
    "ruy": "e4 e5 Nf3 Nc6 Bb5 a6 Ba4 Nf6 O-O Be7 Re1 b5 Bb3 d6 c3 O-O",
    "scandinavian": "e4 d5 exd5 Qxd5 Nc3 Qa5 d4 c6 Nf3 Nf6",
    "qga": "d4 d5 c4 dxc4 Nf3 Nf6 e3 e6 Bxc4 c5",
}
cfg = Config.load(str(tree / "calib" / "ik_real.json"))
cfg.setup = dict(cfg.setup)
CLR_SEARCH = os.environ.get("CLR_SEARCH") != "0"       # CLR_SEARCH=0: the BEFORE numbers of #232 (no clearance search)
cfg.setup["piece_profiles"] = str(tree / "calib" / "piece_profiles.json")
if os.environ.get("IK_HOUSING_BOX_MM"):        # what-if geometry for the wrist camera housing box (camera axes, mm): x0,x1,y0,y1,z0,z1 (default: calib/ik_real.json setup.wrist_housing.box_cam_mm)
    cfg.setup["wrist_housing"] = dict(cfg.setup["wrist_housing"], box_cam_mm=[float(v) for v in os.environ["IK_HOUSING_BOX_MM"].split(",")])
if cfg.hand_eye and not Path(cfg.hand_eye).exists():
    cfg.hand_eye = str(tree / "calib" / "wrist_hand_eye.json")
s = Session(cfg, load_model(str(tree / "calib" / "board_model.json")), DRY, out=lambda *a, **k: None, sleep=lambda x: None)
tw = s.twin
tw.mo.clear_search = CLR_SEARCH
if os.environ.get("CLR_HOUSING") == "1":                # experiment: the wrist housing steers EVERY check of the move (not only the clearance search)
    from ik_chess.motion import MOUNT_REACH
    tw.mo.cl.housing_veto = MOUNT_REACH
w = tw.w
m = w.m
rb = w.meta["robots"][0]
import importlib.util  # noqa: E402
_sp = importlib.util.spec_from_file_location("clr_measure", Path(__file__).resolve().parents[1] / "real" / "clr_measure.py")
clr = importlib.util.module_from_spec(_sp); _sp.loader.exec_module(clr)   # OUR measurement, whatever tree is under test
measure = clr.measure
ONLY = sys.argv[4].split(",") if len(sys.argv) > 4 else None

toks = GAMES[game].split()
board = chess.Board()
rows = []
for i, san in enumerate(toks):
    mv = board.parse_san(san)
    if i % 2 == 0:
        board.push(mv); continue
    if ONLY and san not in ONLY:
        board.push(mv); continue
    b0 = board.copy()
    try:
        rep = s.robot_move(b0, mv)
        p = rep.plan
    except Exception as e:                   # PlanFailed (the planner or its guards refused the move): a result, not a crash
        why = str(e)
        print(dict(game=game, san=san, ok=False, why=why), flush=True)
        rows.append(dict(game=game, san=san, ok=False, why=why))
        board.push(mv)
        continue
    r = dict(game=game, san=san, ok=bool(p.ok), why=p.why, ticks=len(p.traj), dur_s=round(p.duration_s, 1), plan_s=round(p.plan_s, 1), clearance=getattr(p, "clearance", None))
    if p.ok and len(p.traj):
        res, tick_rows = measure(tw, p, b0, mv)
        r.update(res)
        json.dump(tick_rows, open(out.replace(".json", f".{san.replace('+', '').replace('=', '')}.ticks.json"), "w"))
    rows.append(r); print(r, flush=True)
    board.push(mv)
json.dump(dict(tree=str(tree), game=game, rows=rows), open(out, "w"), indent=1)
