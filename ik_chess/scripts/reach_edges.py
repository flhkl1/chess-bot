"""REACH edges only (planner refusals, no execution, no placement claims) for the fixed-station layout (#345).
For one board (57 mm board in spot 0 via --b0mm 57, or board 4), station dx and dy values (negative = board toward the rail), plan the grasp of a pawn on each square with the pick's real grasp-height steps
(GRASP_BUMPS) and report reachable / UNREACHABLE (plan_descent returns None: no IK-feasible heading at <=15 deg) / blocked (planned but no clear heading: a clearance, not a reach, limit), with the square's distance from the pan axis.
Usage: python reach_edges.py BOARD DX_MM "DY DY ..." [--b0mm 57] [--squares a8,b8,...]"""
import sys, os, json, gc, argparse, importlib.util as u
from pathlib import Path
import numpy as np
import chess
ROOT = str(Path(__file__).resolve().parents[2])
sys.path.insert(0, ROOT + "/ik_chess"); sys.path.insert(0, ROOT + "/ik_chess/scripts")
sp = u.spec_from_file_location("rbw", ROOT + "/ik_chess/scripts/reach_bwood.py"); R = u.module_from_spec(sp); sp.loader.exec_module(R)
from ik_chess.motion import Skills, Fail, GRASP_BUMPS, REF_KING_H
from ik_chess.world import SimWorld
if os.environ.get("LIFT_FLOOR_DEG"):          # planner shoulder-lift floor (planner frame): the sim default is -55 (fixed spring mount); Jack's real arm is -7 (docs/DEC3.md, #454)
    from ik_chess import scene as _scene_lf
    _scene_lf.LIFT_PLAN_LIMIT_LONG = float(np.radians(float(os.environ["LIFT_FLOOR_DEG"])))
ap = argparse.ArgumentParser(); ap.add_argument("board", type=int); ap.add_argument("dx", type=float); ap.add_argument("dys"); ap.add_argument("--b0mm", type=float, default=0.0)
ap.add_argument("--squares", default="a8,b8,g8,h8,a1,b1,g1,h1")
A = ap.parse_args(); DX = A.dx / 1000.0
if A.b0mm:
    for b_ in R.J["boards"]:
        if (b_["row"], b_["index"]) == (1, 0):
            hw = 4 * A.b0mm + b_["border_mm"]; b_.update(square_mm=A.b0mm, y_far=round(b_["y_near"] - 2 * hw, 1), x_left=b_["centre_x"] - hw, x_right=b_["centre_x"] + hw)
for dy in [float(v) for v in A.dys.split()]:
    L, bd = R.rb.build(R.J, A.board)
    x, y, th = L.robots[0]; L = L.with_(robots=((x, y + (dy if bd["row"] == 1 else -dy) / 1000.0, th),))
    w = SimWorld(L, seed=7, arm="ext:140,150", offset_frac=0.0)
    b = chess.Board(None); b.set_piece_at(chess.A1, chess.Piece(chess.PAWN, chess.WHITE)); w.setup(b); w.reset_arms(); w.set_rail(0, DX)
    mo = Skills(w, 0, log=None); mo.station_dx = DX; mo.clear_search = True
    name = next(n for n in w.names if "_P_" in n); seed = mo.ready_pose()[:5]; sc_ = mo.tall / REF_KING_H
    out = {}
    for sq in A.squares.split(","):
        xy = np.asarray(L.square_xy(sq), float); st = "UNREACHABLE"
        for bump in GRASP_BUMPS:
            mo.gh_bump = bump * sc_
            try:
                plan = mo.plan_descent(name, xy, seed, mo.z_top)
            except Fail:
                plan = None
            if plan is not None:
                st = "blocked" if plan.get("blocked") else "reachable"
                if st == "reachable":
                    break
        mo.gh_bump = 0.0
        out[sq] = (st, round(float(np.linalg.norm(xy - np.asarray(w.kins[0].pan_xy))) * 1000))
    print("RE", json.dumps(dict(board=A.board, b0mm=A.b0mm or None, dx=A.dx, dy=dy, cells=out)), flush=True)
    del w, mo; gc.collect()
