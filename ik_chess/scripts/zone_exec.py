"""#429 step 2b: EXECUTED picks at the extreme squares of one board placement (x, gap, yaw) on the long arm, single board, fixed arm (the sim's default pads and spring of the tree this runs from; PR #368 makes the stiff pads at 0.8 the default).
Per square: a new world with the board moved by the placement (layout centre, yaw and clock moved along), the pawn on the square; OUT hop (pick the pawn there, put it 2 ranks toward the board's middle, go_home), BACK hop (re-pick,
put it down on the square, settle 0.5 s, go_home); pass = both hops end upright (<3 deg) within 5 mm and no Fail. Records reach (mm from the pan axis), the grasp tilt of the OUT hop and the put-down tilt of the BACK hop (both <= 15 deg by planner limit).
Usage: python zone_exec.py BOARD X_MM GAP_MM YAW_DEG SQUARES [--fresh-mode IK_SERVO=ff via the environment]"""
import sys, os, json, gc, importlib.util as u
from pathlib import Path
import numpy as np
import chess
ROOT = str(Path(__file__).resolve().parents[2])
sys.path.insert(0, ROOT + "/ik_chess")
sp = u.spec_from_file_location("mc", ROOT + "/ik_chess/scripts/matrix_check.py"); MC = u.module_from_spec(sp); sp.loader.exec_module(MC)
from ik_chess.geometry import layout_for
from ik_chess.motion import Skills, Fail
from ik_chess.world import SimWorld
RISER = {"b45": 40.0, "b50": 40.0, "b57": 60.0}
if os.environ.get("RISER_MM") is not None:
    RISER = {k: float(os.environ["RISER_MM"]) for k in ("team27", "b35", "b45", "b50", "b57")}        # e.g. 0 = the base flat on the table (Jack's rig)
if os.environ.get("LIFT_FLOOR_DEG"):
    import numpy as _np
    from ik_chess import scene as _scene
    _scene.LIFT_PLAN_LIMIT_LONG = float(_np.radians(float(os.environ["LIFT_FLOOR_DEG"])))        # planner shoulder-lift floor (planner frame): -55 = the sim default, -7 = Jack's real arm (DEC3.md)
bn, X, GAP, YAW = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4])
SQS = sys.argv[5].split(",")
b = MC.BOARDS[bn]
pset = MC.resolve_set("measured")


def build():
    L0 = layout_for(b["square"], "ext:140,150", border=b["border"], piece_set=pset, near_gap=0.100, robot_white=True)
    L0 = L0.with_(hinge_gap=b["hinge"], board_thick=b["thick"], arm_raise=RISER.get(bn, 5.5) * 1e-3)
    cy = 0.0388 + GAP / 1000.0 + 4 * b["square"]
    dx, dy = X / 1000.0 - L0.center[0], cy - L0.center[1]
    cc = L0.clock_center
    return L0.with_(center=(X / 1000.0, cy), yaw_deg=L0.yaw_deg + YAW, clock_center=(cc[0] + dx, cc[1] + dy))


def inward(sq):
    r = int(sq[1]); return sq[0] + str(r + 2 if r <= 4 else r - 2)


def hop(w, L, mo, name, to, tag):
    mo.gh_bump = 0.0; mo.focus = None; mo._kind = "move"; mo.est_xy = None; mo._placed = None; mo._reach = {}
    rec = dict(tag=tag, to=to)
    try:
        mo.pick(name, np.asarray(w.pos(name)[:2], float))
        rec["grasp_tilt_deg"] = float(mo.grasp_plan["tilt"]) if getattr(mo, "grasp_plan", None) and "tilt" in mo.grasp_plan else None
        mo.place(np.asarray(L.square_xy(to), float), where=("sq", to))
        rec["place_tilt_deg"] = float(mo.tilt_used[-1]) if mo.tilt_used else None
        mo.srv.wait(0.5)
        mo.go_home()
        rec["err_mm"] = round(float(np.linalg.norm(w.pos(name)[:2] - np.asarray(L.square_xy(to))) * 1000), 2)
        rec["rest_tilt_deg"] = round(float(w.tilt_deg(name)), 1)
        rec["ok"] = bool(rec["err_mm"] < 5.0 and rec["rest_tilt_deg"] < 3.0)
    except Fail as e:
        rec.update(ok=False, fail=[e.phase, str(e)[:180]])
    return rec


commit = os.popen(f"git -C {ROOT} rev-parse --short HEAD").read().strip()
for sq in SQS:
    L = build()
    w = SimWorld(L, seed=7, arm="ext:140,150", offset_frac=0.0)
    bd = chess.Board(None); bd.set_piece_at(chess.parse_square(sq), chess.Piece({"P": chess.PAWN, "N": chess.KNIGHT, "B": chess.BISHOP, "R": chess.ROOK, "Q": chess.QUEEN, "K": chess.KING}[os.environ.get("ZE_PIECE", "P")], chess.WHITE))
    w.setup(bd); w.reset_arms()
    mo = Skills(w, 0, log=None); mo.clear_search = True
    name = next(n for n, v in w.where.items() if v == ("sq", sq))
    reach = round(float(np.linalg.norm(np.asarray(L.square_xy(sq), float) - np.asarray(w.kins[0].pan_xy)) * 1000))
    out = hop(w, L, mo, name, inward(sq), "out")
    back = hop(w, L, mo, name, sq, "back") if out["ok"] else None
    print("ZE", json.dumps(dict(commit=commit, board=bn, x_mm=X, gap_mm=GAP, yaw_deg=YAW, servo=os.environ.get("IK_SERVO", "default"), sq=sq, reach_mm=reach, out=out, back=back, passed=bool(out["ok"] and back and back["ok"]))), flush=True)
    del w, mo; gc.collect()