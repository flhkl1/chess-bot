"""#345 slides: EXECUTED hops with the carriage free to slide (the user's far-corner exception extended to every square that needs it). Layout as station_corners.py (one B-wood board, long arm, soft servo loop when IK_SERVO=ff).
Each hop spec SRC:DST@A,B (dx mm of the carriage from the board centre; the carriage STARTS at the default station -170 mm):
   slide empty to A (arm at rest) -> pick the pawn on SRC at A -> if B != A: carry pose over the plate (carry_to_plate), slide with the pawn in the jaws to B -> place on DST at B -> go_home -> slide back to -170.
A hop is CLEAN when no Fail, the pawn stands upright (< 3 deg) and within 5 mm of DST after the arm has left, and the pawn did not shift in the jaws during the slide (< 8 mm, as graveyard_leg). Times are sim seconds.
Usage: python slide_exec.py BOARD DY [--b0mm 57] SPEC [SPEC ...]    -> SE json line per hop"""
import sys, os, json, gc, time, subprocess, importlib.util as u
from pathlib import Path
import numpy as np
import chess
ROOT = str(Path(__file__).resolve().parents[2])
sys.path.insert(0, ROOT + "/ik_chess")
sp = u.spec_from_file_location("rbw", ROOT + "/ik_chess/scripts/reach_bwood.py"); R = u.module_from_spec(sp); sp.loader.exec_module(R)
from ik_chess.motion import Skills, Fail
from ik_chess.world import SimWorld
if os.environ.get("LIFT_FLOOR_DEG"):
    from ik_chess import scene as _s
    _s.LIFT_PLAN_LIMIT_LONG = float(np.radians(float(os.environ["LIFT_FLOOR_DEG"])))
args = sys.argv[1:]
BOARD = int(args[0]); DY = float(args[1]) / 1000.0; rest = args[2:]
B0 = 0.0
if rest and rest[0] == "--b0mm":
    B0 = float(rest[1]); rest = rest[2:]
SPECS = rest
ST = float(os.environ.get("SE_ST_MM", "-170")) / 1000.0
ARM = os.environ.get("ARM", "ext:140,150")
COMMIT = subprocess.run(["git", "-C", ROOT, "rev-parse", "--short", "HEAD"], capture_output=True, text=True).stdout.strip()


def make():
    for c_ in R.J["clocks"]:       # USER 12-05: clocks are removed globally; the bodies are parked 5 m away at 1 mm so no layout statics or neighbour boxes contain them
        c_["x"], c_["y"], c_["size_mm"] = -5000.0, -5000.0, [1.0, 1.0, 1.0]
    if B0:
        for b_ in R.J["boards"]:
            if (b_["row"], b_["index"]) == (1, 0):
                hw = 4 * B0 + b_["border_mm"]
                b_.update(square_mm=B0, y_far=round(b_["y_near"] - 2 * hw, 1), x_left=b_["centre_x"] - hw, x_right=b_["centre_x"] + hw)
    L, bd = R.rb.build(R.J, BOARD, None, arm=ARM)
    if DY:
        x, y, th = L.robots[0]
        L = L.with_(robots=((x, y + (DY if bd["row"] == 1 else -DY), th),))
    return SimWorld(L, seed=7, arm=ARM, offset_frac=0.0), L, bd


def run(spec):
    mv, ab = spec.split("@"); src, dst = mv.split(":"); A, Bx = [float(v) / 1000.0 for v in ab.split(",")]
    b = chess.Board(None); b.set_piece_at(chess.parse_square(src), chess.Piece(chess.PAWN, chess.WHITE))
    w, L, bd = make()
    w.setup(b); w.reset_arms(); w.set_rail(0, ST)
    mo = Skills(w, 0, log=None); mo.station_dx = ST; mo.clear_search = True
    name = next(n for n, v in w.where.items() if v == ("sq", src))
    rec = dict(spec=spec, board=BOARD, dy=DY * 1000, b0mm=B0, floor=os.environ.get("LIFT_FLOOR_DEG", "-55"), servo=os.environ.get("IK_SERVO", "default"), A_mm=A * 1000, B_mm=Bx * 1000, commit=COMMIT)
    T = lambda: float(w.d.time)
    t0 = T(); tm = dict(pre=0.0, carry_pose=0.0, carry_slide=0.0, back=0.0)
    site = w.meta["robots"][0]["site"]
    try:
        if abs(A - ST) > 1e-4:
            ts = T(); mo.slide_x = A; mo._rail_hop(A); tm["pre"] = T() - ts
        mo.slide_x = A
        ts = T(); mo.pick(name, np.asarray(w.pos(name)[:2], float)); rec["pick_s"] = round(T() - ts, 2)
        if abs(Bx - A) > 1e-4:
            off0 = np.asarray(w.pos(name)[:2]) - np.asarray(w.d.site_xpos[site][:2])
            ts = T(); mo.carry_to_plate(); tm["carry_pose"] = T() - ts
            off1 = np.asarray(w.pos(name)[:2]) - np.asarray(w.d.site_xpos[site][:2])
            mo.slide_x = Bx
            ts = T(); mo._rail_hop(Bx); tm["carry_slide"] = T() - ts
            off2 = np.asarray(w.pos(name)[:2]) - np.asarray(w.d.site_xpos[site][:2])
            rec["jaw_shift_mm"] = round(float(np.linalg.norm(off2 - off1) * 1000), 2)
            if w.pos(name)[2] < L.board_top - 0.01 or np.linalg.norm(off2 - off1) > 0.008:
                raise Fail("carry", f"the pawn shifted {np.linalg.norm(off2 - off1) * 1000:.1f} mm in the jaws (or fell) during the slide")
        ts = T(); mo.place(np.asarray(L.square_xy(dst), float), where=("sq", dst)); rec["place_s"] = round(T() - ts, 2)
        mo.srv.wait(0.5)
        rec["err_mm"] = round(float(np.linalg.norm(w.pos(name)[:2] - np.asarray(L.square_xy(dst))) * 1000), 1); rec["tilt"] = round(float(w.tilt_deg(name)), 1)
        mo.slide_x = None
        mo.go_home()
        if abs(float(w.d.qpos[w.meta["robots"][0]["rail"]["qadr"]]) - ST) > 1e-3:
            ts = T(); mo._rail_hop(ST); tm["back"] = T() - ts
        rec["err_after_home_mm"] = round(float(np.linalg.norm(w.pos(name)[:2] - np.asarray(L.square_xy(dst))) * 1000), 1); rec["tilt_after_home"] = round(float(w.tilt_deg(name)), 1)
        rec["clean"] = bool(rec["err_after_home_mm"] < 5.0 and rec["tilt_after_home"] < 3.0)
    except Fail as e:
        rec.update(clean=False, fail=[e.phase, str(e)[:260]], tilt=round(float(w.tilt_deg(name)), 1))
    rec["slide_times_s"] = {k: round(v, 2) for k, v in tm.items()}
    rec["extra_s"] = round(sum(tm.values()), 2)
    rec["total_s"] = round(T() - t0, 1)
    print("SE", json.dumps(rec), flush=True)
    del w, mo; gc.collect()


for s in SPECS:
    run(s)
